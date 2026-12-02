// =============================================================================
//  PokéEsp — ESP32-S3-CAM + YOLO26n (INT8)
//  Servidor HTTP com stream MJPEG ao vivo e inferência sob demanda.
//
//  Rotas:
//    porta 80  →  /        página da PokéEsp (HTML + JS embutidos)
//    porta 80  →  /infer   captura 1 frame, roda o YOLO e devolve JSON
//    porta 81  →  /stream  vídeo MJPEG (servidor separado, para não travar o /infer)
//
//  Os dados didáticos (tipo, peso, altura, status...) são buscados pelo
//  NAVEGADOR na PokéAPI. O ESP32 não precisa de internet, só de Wi-Fi local.
// =============================================================================
#include "dl_model_base.hpp"
#include "esp_camera.h"
#include "esp_log.h"
#include "esp_timer.h"
#include "esp_heap_caps.h"
#include "nvs_flash.h"
#include "yolo26.hpp"
#include <cmath>
#include <string.h>
#include <stdio.h>
#include <vector>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "esp_http_server.h"

#include "pokemon_classes.hpp"
#include "detection_logic/detection_logic.hpp"
#include "credentials.h"

static const char *TAG = "Pokedex_HTTP";

#define SCORE_MINIMO 0.25
#define MODEL_INPUT_SIZE 320   // lado (quadrado) da entrada do modelo; as caixas vêm nesse espaço

const char **current_classes = pokemon_classes;
extern const uint8_t model_binary_start[] asm(MODEL_SYMBOL_STR);

// =========================================================================
// 📷 PINOS DA CÂMERA
// =========================================================================
#define PWDN_GPIO_NUM  -1
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM  15
#define SIOD_GPIO_NUM  4
#define SIOC_GPIO_NUM  5
#define Y2_GPIO_NUM    11
#define Y3_GPIO_NUM    9
#define Y4_GPIO_NUM    8
#define Y5_GPIO_NUM    10
#define Y6_GPIO_NUM    12
#define Y7_GPIO_NUM    18
#define Y8_GPIO_NUM    17
#define Y9_GPIO_NUM    16
#define VSYNC_GPIO_NUM 6
#define HREF_GPIO_NUM  7
#define PCLK_GPIO_NUM  13

// =========================================================================
// 🧠 ESTADO GLOBAL
// =========================================================================
static dl::Model *g_model = nullptr;
static YOLO26 *g_processor = nullptr;
static SemaphoreHandle_t g_cam_mutex = nullptr;  // evita /stream e /infer disputarem a câmera
static uint8_t *g_last_jpg = nullptr;            // cópia do JPEG usado na última inferência (PSRAM)
static size_t g_last_len = 0;
static size_t g_last_cap = 0;

// =========================================================================
// 📶 WIFI (modo Station)
// =========================================================================
static void wifi_event_handler(void *arg, esp_event_base_t event_base,
                               int32_t event_id, void *event_data) {
    if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_START) {
        esp_wifi_connect();
    } else if (event_base == WIFI_EVENT && event_id == WIFI_EVENT_STA_DISCONNECTED) {
        ESP_LOGW(TAG, "WiFi desconectado. Reconectando...");
        esp_wifi_connect();
    } else if (event_base == IP_EVENT && event_id == IP_EVENT_STA_GOT_IP) {
        ip_event_got_ip_t *event = (ip_event_got_ip_t *)event_data;
        ESP_LOGI(TAG, "WiFi conectado! Abra no navegador: http://" IPSTR, IP2STR(&event->ip_info.ip));
    }
}

void init_wifi(void) {
    esp_netif_init();
    esp_event_loop_create_default();
    esp_netif_create_default_wifi_sta();

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    esp_wifi_init(&cfg);

    esp_event_handler_instance_register(WIFI_EVENT, ESP_EVENT_ANY_ID, &wifi_event_handler, NULL, NULL);
    esp_event_handler_instance_register(IP_EVENT, IP_EVENT_STA_GOT_IP, &wifi_event_handler, NULL, NULL);

    wifi_config_t wifi_config = {};
    strncpy((char *)wifi_config.sta.ssid, WIFI_SSID, sizeof(wifi_config.sta.ssid) - 1);
    strncpy((char *)wifi_config.sta.password, WIFI_PASS, sizeof(wifi_config.sta.password) - 1);

    esp_wifi_set_mode(WIFI_MODE_STA);
    esp_wifi_set_config(WIFI_IF_STA, &wifi_config);
    esp_wifi_start();
    esp_wifi_set_ps(WIFI_PS_NONE);  // sem economia de energia: stream mais fluido
}

// =========================================================================
// 📷 CÂMERA
// =========================================================================
void init_camera() {
    camera_config_t config = {};  // zera tudo (evita lixo em campos não preenchidos)
    config.ledc_channel = LEDC_CHANNEL_0;
    config.ledc_timer = LEDC_TIMER_0;
    config.pin_d0 = Y2_GPIO_NUM;
    config.pin_d1 = Y3_GPIO_NUM;
    config.pin_d2 = Y4_GPIO_NUM;
    config.pin_d3 = Y5_GPIO_NUM;
    config.pin_d4 = Y6_GPIO_NUM;
    config.pin_d5 = Y7_GPIO_NUM;
    config.pin_d6 = Y8_GPIO_NUM;
    config.pin_d7 = Y9_GPIO_NUM;
    config.pin_xclk = XCLK_GPIO_NUM;
    config.pin_sccb_sda = SIOD_GPIO_NUM;
    config.pin_sccb_scl = SIOC_GPIO_NUM;
    config.pin_vsync = VSYNC_GPIO_NUM;
    config.pin_href = HREF_GPIO_NUM;
    config.pin_pclk = PCLK_GPIO_NUM;
    config.pin_pwdn = PWDN_GPIO_NUM;
    config.pin_reset = RESET_GPIO_NUM;
    config.sccb_i2c_port = 0;

    config.xclk_freq_hz = 10000000;  // 10MHz para estabilidade de DMA no S3
    config.pixel_format = PIXFORMAT_JPEG;
    config.frame_size = FRAMESIZE_320X320;
    config.jpeg_quality = 15;
    config.fb_count = 2;
    config.fb_location = CAMERA_FB_IN_PSRAM;
    config.grab_mode = CAMERA_GRAB_LATEST;  // sempre o frame mais recente (stream e /infer)

    if (esp_camera_init(&config) != ESP_OK) {
        ESP_LOGE(TAG, "Falha fatal: camera nao inicializou.");
        vTaskDelay(portMAX_DELAY);
    }

    // Orientação da imagem (corrigida no sensor, então vale para o stream E para a inferência)
    sensor_t *sensor = esp_camera_sensor_get();
    if (sensor) {
        sensor->set_hmirror(sensor, 1);   // espelho horizontal: 1 liga, 0 desliga (se ficar espelhado, troque)
        sensor->set_vflip(sensor, 0);     // vire para 1 se a imagem estiver de cabeça pra baixo
    }
}

// =========================================================================
// 🎨 INTERFACE WEB (HTML + CSS + JS)
// =========================================================================
static const char INDEX_HTML[] = R"rawliteral(<!DOCTYPE html>
<html lang="pt-BR">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1, viewport-fit=cover">
<meta name="theme-color" content="#991b1b">
<meta name="mobile-web-app-capable" content="yes">
<meta name="apple-mobile-web-app-capable" content="yes">
<title>PokéEsp</title>
<link rel="preconnect" href="https://fonts.googleapis.com">
<link rel="preconnect" href="https://fonts.gstatic.com" crossorigin>
<link href="https://fonts.googleapis.com/css2?family=Press+Start+2P&display=swap" rel="stylesheet">
<style>
:root{
  --red:#d92b2b; --red-d:#8f1d1d; --red-l:#f05252;
  --lcd:#a3c46f; --ink:#1d3512;
  --px:'Press Start 2P', ui-monospace, Menlo, Consolas, monospace;
}
*{box-sizing:border-box; -webkit-tap-highlight-color:transparent}
html,body{margin:0; -webkit-text-size-adjust:100%; text-size-adjust:100%}
body{
  min-height:100vh; min-height:100dvh; display:flex; justify-content:center; align-items:flex-start;
  padding:max(16px, env(safe-area-inset-top)) max(10px, env(safe-area-inset-right)) max(28px, env(safe-area-inset-bottom)) max(10px, env(safe-area-inset-left)); font-family:system-ui,-apple-system,"Segoe UI",Roboto,sans-serif;
  background:
    radial-gradient(circle at 50% -10%, #3a3a52 0, transparent 55%),
    #15151d;
  color:#111;
}
.dex{
  width:100%; max-width:440px; padding:16px 16px 20px; border-radius:26px 26px 22px 22px;
  background:linear-gradient(165deg,var(--red-l),var(--red) 38%,var(--red-d));
  border:3px solid #6b1414;
  box-shadow:0 24px 50px rgba(0,0,0,.55), inset 0 2px 0 rgba(255,255,255,.35), inset 0 -7px 0 rgba(0,0,0,.22);
}

/* ---------- topo ---------- */
.top{display:flex; align-items:center; gap:14px; padding-bottom:14px; margin-bottom:14px; border-bottom:4px solid rgba(0,0,0,.25)}
.lens{
  flex:none; width:58px; height:58px; border-radius:50%; border:4px solid #f1f5f9;
  background:radial-gradient(circle at 34% 30%, #fff 0 7%, #bae6fd 8% 22%, #0ea5e9 23% 60%, #075985 100%);
  box-shadow:0 0 0 3px rgba(0,0,0,.4), 0 0 16px rgba(56,189,248,.8);
}
.leds{display:flex; gap:7px; margin-bottom:9px}
.led{width:12px; height:12px; border-radius:50%; border:2px solid rgba(0,0,0,.45)}
.led.r{background:#fecaca; box-shadow:0 0 7px #f87171}
.led.y{background:#fde68a; box-shadow:0 0 7px #fbbf24}
.led.g{background:#bbf7d0; box-shadow:0 0 7px #4ade80}
h1{margin:0; font-family:var(--px); font-weight:400; font-size:clamp(17px, 5.6vw, 24px); line-height:1.3; color:#fff; text-shadow:2px 2px 0 rgba(0,0,0,.35)}

/* ---------- visor da câmera ---------- */
.bezel{background:#e5e7eb; border-radius:14px 14px 14px 38px; padding:14px 14px 12px; box-shadow:inset 0 3px 6px rgba(0,0,0,.35), 0 2px 0 rgba(255,255,255,.25)}
.screen{position:relative; aspect-ratio:1/1; overflow:hidden; background:#050505; border:3px solid #111; border-radius:8px; box-shadow:inset 0 0 22px rgba(0,0,0,.85)}
.screen img,.screen canvas{position:absolute; inset:0; width:100%; height:100%; object-fit:cover}
.screen canvas{display:none}
.screen::after{content:""; position:absolute; inset:0; pointer-events:none; z-index:2; background:repeating-linear-gradient(0deg, rgba(0,0,0,.13) 0 1px, transparent 1px 3px)}
.c{position:absolute; width:22px; height:22px; z-index:3; border:0 solid rgba(255,255,255,.8); pointer-events:none}
.c.a{top:10px; left:10px; border-top-width:3px; border-left-width:3px}
.c.b{top:10px; right:10px; border-top-width:3px; border-right-width:3px}
.c.c2{bottom:10px; left:10px; border-bottom-width:3px; border-left-width:3px}
.c.d{bottom:10px; right:10px; border-bottom-width:3px; border-right-width:3px}
.scan{display:none; position:absolute; left:0; right:0; top:0; height:3px; z-index:3; background:linear-gradient(90deg,transparent,#4ade80,transparent); box-shadow:0 0 14px #4ade80; animation:sweep 1.1s ease-in-out infinite alternate}
.screen.busy .scan{display:block}
@keyframes sweep{to{top:calc(100% - 3px)}}

.status{display:flex; align-items:center; gap:8px; margin-top:11px; font-family:var(--px); font-size:clamp(8px, 2.5vw, 10px); line-height:1.5; color:#374151}
.dot{width:10px; height:10px; border-radius:50%; background:#9ca3af}
.dot.live{background:#22c55e; box-shadow:0 0 8px #22c55e; animation:blink 1.6s infinite}
.dot.busy{background:#f59e0b; box-shadow:0 0 8px #f59e0b; animation:blink .5s infinite}
.dot.frozen{background:#3b82f6; box-shadow:0 0 8px #3b82f6}
.dot.err{background:#ef4444; box-shadow:0 0 8px #ef4444}
@keyframes blink{50%{opacity:.35}}

/* ---------- controles ---------- */
.controls{display:flex; align-items:center; gap:14px; margin:18px 2px 4px}
.btn{
  flex:1; min-height:56px; padding:14px 10px; font-family:var(--px); font-size:clamp(11px, 3.4vw, 14px); color:#fff; cursor:pointer;
  touch-action:manipulation; user-select:none; -webkit-user-select:none;
  border:3px solid #0f172a; border-radius:14px; text-shadow:1px 1px 0 rgba(0,0,0,.4);
  background:linear-gradient(#60a5fa,#2563eb); box-shadow:0 5px 0 #1e3a8a, 0 9px 12px rgba(0,0,0,.4);
  transition:transform .08s, box-shadow .08s;
}
.btn:active:not(:disabled){transform:translateY(4px); box-shadow:0 1px 0 #1e3a8a, 0 3px 6px rgba(0,0,0,.4)}
.btn:focus-visible{outline:3px solid #fde047; outline-offset:3px}
.btn:disabled{cursor:wait; filter:grayscale(.7) brightness(.85)}
.btn.again{background:linear-gradient(#fde047,#f59e0b); color:#2b1700; text-shadow:none; box-shadow:0 5px 0 #92400e, 0 9px 12px rgba(0,0,0,.4)}
.btn.again:active:not(:disabled){box-shadow:0 1px 0 #92400e, 0 3px 6px rgba(0,0,0,.4)}
.dpad{position:relative; flex:none; width:56px; height:56px}
.dpad::before,.dpad::after{content:""; position:absolute; background:#1f2937; border-radius:5px; box-shadow:0 3px 0 #0b1018}
.dpad::before{left:19px; right:19px; top:0; bottom:0}
.dpad::after{top:19px; bottom:19px; left:0; right:0}

/* ---------- tela de informações (LCD) ---------- */
.lcd{
  margin-top:18px; padding:14px; min-height:120px; color:var(--ink); background:var(--lcd);
  border:4px solid #0f172a; border-radius:10px; box-shadow:inset 0 0 20px rgba(0,0,0,.4);
  font-family:"Courier New", ui-monospace, Menlo, monospace; font-weight:700; font-size:14px; line-height:1.45; overflow-wrap:anywhere;
}
.lcd .hint{margin:0; opacity:.85}
.lcd .warn{margin:10px 0 0; font-size:12px; padding:8px; border:2px dashed var(--ink); border-radius:6px}
.head{display:flex; gap:12px; align-items:center}
.sprite{flex:none; width:96px; height:96px; object-fit:contain; background:rgba(255,255,255,.28); border:2px solid var(--ink); border-radius:8px}
.sprite.empty{display:grid; place-items:center; font-family:var(--px); font-size:20px}
.id{margin:0 0 4px; font-size:12px; opacity:.8}
h2{margin:0 0 6px; font-family:var(--px); font-weight:400; font-size:14px; line-height:1.35; word-break:break-word}
.genus{margin:6px 0 0; font-size:12px; opacity:.85}
.types{display:flex; flex-wrap:wrap; gap:6px}
.type{padding:3px 9px; border-radius:999px; font-family:var(--px); font-size:8px; line-height:1.6; color:#fff; border:2px solid rgba(0,0,0,.55); text-shadow:1px 1px 0 rgba(0,0,0,.45)}
.facts{display:grid; grid-template-columns:1fr 1fr; gap:8px; margin:14px 0 0}
.fact{padding:8px 10px; background:rgba(255,255,255,.25); border:2px solid var(--ink); border-radius:6px}
.fact small{display:block; font-size:11px; opacity:.8}
.fact b{font-size:16px}
.fact.wide{grid-column:1/-1}
.desc{margin:14px 0 0; font-size:13px; font-style:italic}
.desc small{display:block; margin-top:3px; font-style:normal; font-size:11px; opacity:.7}
.stats{margin-top:14px; display:grid; gap:6px}
.stat{display:grid; grid-template-columns:minmax(64px, 84px) 1fr 32px; align-items:center; gap:8px; font-size:12px}
.stat .bar{height:10px; background:rgba(255,255,255,.3); border:2px solid var(--ink); border-radius:3px; overflow:hidden}
.stat .bar i{display:block; height:100%; background:var(--ink)}
.stat span:last-child{text-align:right}
.conf{margin-top:14px; padding-top:10px; border-top:2px dashed var(--ink); font-size:12px}
.conf .bar{height:10px; margin-top:6px; background:rgba(255,255,255,.3); border:2px solid var(--ink); border-radius:3px; overflow:hidden}
.conf .bar i{display:block; height:100%; background:var(--ink)}
.dots::after{content:""; animation:dots 1.2s steps(4) infinite}
@keyframes dots{0%{content:""}25%{content:"."}50%{content:".."}75%{content:"..."}}
/* celulares pequenos */
@media (max-width:360px){
  body{padding-left:8px; padding-right:8px}
  .dex{padding:12px 12px 16px; border-radius:20px}
  .top{gap:10px}
  .lens{width:46px; height:46px}
  .bezel{padding:10px}
  .lcd{padding:12px; font-size:13px}
  .sprite{width:80px; height:80px}
  .stat{grid-template-columns:62px 1fr 28px; gap:6px; font-size:11px}
  .fact b{font-size:14px}
}

/* tablets e celular deitado: câmera à esquerda, dados à direita */
@media (min-width:720px), (min-width:560px) and (orientation:landscape){
  body{align-items:center; padding-top:max(24px, env(safe-area-inset-top)); padding-bottom:max(24px, env(safe-area-inset-bottom))}
  .dex{
    max-width:1000px; padding:18px 22px 24px; column-gap:22px; align-items:start;
    display:grid; grid-template-columns:minmax(0, 1fr) minmax(0, 1.1fr);
    grid-template-areas:"top top" "cam lcd" "ctl lcd";
  }
  .top{grid-area:top}
  .bezel{grid-area:cam}
  .controls{grid-area:ctl}
  .lcd{grid-area:lcd; margin-top:0; align-self:stretch; font-size:15px}
  .screen{width:min(100%, 72vh); margin-inline:auto}
  .sprite{width:120px; height:120px}
  h2{font-size:16px}
}
@media (min-width:1024px){
  .dex{max-width:1080px}
  .lcd{font-size:16px}
}

@media (prefers-reduced-motion:reduce){*{animation:none!important}}
</style>
</head>
<body>
<main class="dex">
  <header class="top">
    <div class="lens" aria-hidden="true"></div>
    <div>
      <div class="leds" aria-hidden="true"><span class="led r"></span><span class="led y"></span><span class="led g"></span></div>
      <h1>PokéEsp</h1>
    </div>
  </header>

  <section class="bezel">
    <div class="screen" id="screen">
      <img id="cam" alt="Câmera ao vivo">
      <canvas id="cv"></canvas>
      <div class="scan"></div>
      <span class="c a"></span><span class="c b"></span><span class="c c2"></span><span class="c d"></span>
    </div>
    <div class="status"><span class="dot" id="dot"></span><span id="st">Ligando a câmera</span></div>
  </section>

  <div class="controls">
    <button class="btn" id="btn" type="button">Analisar</button>
    <div class="dpad" aria-hidden="true"></div>
  </div>

  <section class="lcd" id="lcd" aria-live="polite">
    <p class="hint">Aponte a câmera pra um Pokémon e toque em <b>Analisar</b>.</p>
  </section>
</main>

<script>
const STREAM_URL = `http://${location.hostname}:81/stream`;
const BLANK = 'data:image/gif;base64,R0lGODlhAQABAAAAACH5BAEKAAEALAAAAAABAAEAAAICTAEAOw==';
const $ = id => document.getElementById(id);
const cam = $('cam'), cv = $('cv'), screen = $('screen'), btn = $('btn'), lcd = $('lcd'), st = $('st'), dot = $('dot');

const TIPO = {normal:'Normal',fire:'Fogo',water:'Água',grass:'Planta',electric:'Elétrico',ice:'Gelo',fighting:'Lutador',poison:'Venenoso',ground:'Terrestre',flying:'Voador',psychic:'Psíquico',bug:'Inseto',rock:'Pedra',ghost:'Fantasma',dragon:'Dragão',dark:'Sombrio',steel:'Aço',fairy:'Fada'};
const COR = {normal:'#8a8a6a',fire:'#e8631c',water:'#3b7de0',grass:'#4fa83d',electric:'#d4a90a',ice:'#52b8b8',fighting:'#b3281f',poison:'#913a91',ground:'#b8962f',flying:'#7d6fd6',psychic:'#e0457b',bug:'#8a9a14',rock:'#8c7a28',ghost:'#5c4880',dragon:'#4a1fd1',dark:'#5a4638',steel:'#7e7e9c',fairy:'#d878a0'};
const STAT = {hp:'HP',attack:'Ataque',defense:'Defesa','special-attack':'Atq. Esp.','special-defense':'Def. Esp.',speed:'Veloc.'};

let mode = 'live';            // live | busy | frozen
const cache = new Map();

const sleep = ms => new Promise(r => setTimeout(r, ms));
const esc = s => String(s).replace(/[&<>"']/g, c => ({'&':'&amp;','<':'&lt;','>':'&gt;','"':'&quot;',"'":'&#39;'}[c]));
const cap = s => s.charAt(0).toUpperCase() + s.slice(1);

// "Mr. Mime" -> "mr-mime", "Nidoran♀" -> "nidoran-f", "Farfetch'd" -> "farfetchd"
function toSlug(n){
  return n.toLowerCase().replace('♀','-f').replace('♂','-m').replace(/é/g,'e')
    .replace(/[.'’:]/g,'').replace(/\s+/g,'-').replace(/-+/g,'-').replace(/-$/,'');
}

function setStatus(text, cls){ st.textContent = text; dot.className = 'dot ' + cls; }

function startLive(){
  mode = 'live';
  cv.style.display = 'none'; cam.style.display = 'block';
  screen.classList.remove('busy');
  cam.src = STREAM_URL + '?t=' + Date.now();
  btn.textContent = 'Analisar'; btn.classList.remove('again'); btn.disabled = false;
  setStatus('Ao vivo', 'live');
}

cam.addEventListener('error', () => {
  if (mode !== 'live') return;
  setStatus('Câmera sem sinal, tentando de novo', 'err');
  setTimeout(() => { if (mode === 'live') cam.src = STREAM_URL + '?t=' + Date.now(); }, 2000);
});
cam.addEventListener('load', () => { if (mode === 'live') setStatus('Ao vivo', 'live'); });

// Economiza CPU/Wi-Fi do ESP32 quando a aba fica em segundo plano
document.addEventListener('visibilitychange', () => {
  if (mode !== 'live') return;
  if (document.hidden) cam.src = BLANK; else startLive();
});

async function getJSON(url, ms = 8000){
  const ctl = new AbortController(); const t = setTimeout(() => ctl.abort(), ms);
  try {
    const r = await fetch(url, {signal: ctl.signal});
    if (!r.ok) throw new Error('HTTP ' + r.status);
    return await r.json();
  } finally { clearTimeout(t); }
}

async function getPoke(slug){
  if (cache.has(slug)) return cache.get(slug);
  const p = await getJSON('https://pokeapi.co/api/v2/pokemon/' + slug);
  let s = null;
  try { s = await getJSON(p.species.url); } catch (e) {}
  const out = {p, s};
  cache.set(slug, out);
  return out;
}

function confBlock(d){
  const pct = Math.round(d.conf * 100);
  return `<div class="conf">Certeza: ${pct}% · análise feita em ${d.ms} ms
    <div class="bar"><i style="width:${pct}%"></i></div></div>`;
}

function renderBasic(d, aviso){
  lcd.innerHTML = `
    <div class="head">
      <div class="sprite empty">?</div>
      <div><h2>${esc(d.pokemon)}</h2></div>
    </div>
    ${aviso ? `<p class="warn">${esc(aviso)}</p>` : ''}
    ${confBlock(d)}`;
}

function renderFull(d, {p, s}){
  const num = '#' + String(p.id).padStart(3, '0');
  const art = p.sprites?.other?.['official-artwork']?.front_default || p.sprites?.front_default || '';
  const tipos = p.types.map(t => t.type.name);
  const genus = s?.genera?.find(g => g.language.name === 'en')?.genus || '';
  const flav = s?.flavor_text_entries?.filter(e => e.language.name === 'en').pop()?.flavor_text.replace(/[\n\f\r]+/g, ' ') || '';
  const hab = p.abilities.map(a => cap(a.ability.name.replace(/-/g, ' '))).join(', ');
  const stats = p.stats.map(x => `
      <div class="stat"><span>${STAT[x.stat.name] || x.stat.name}</span>
      <div class="bar"><i style="width:${Math.min(100, x.base_stat / 255 * 100)}%"></i></div>
      <span>${x.base_stat}</span></div>`).join('');

  lcd.innerHTML = `
    <div class="head">
      ${art ? `<img class="sprite" src="${esc(art)}" alt="${esc(d.pokemon)}">` : `<div class="sprite empty">?</div>`}
      <div>
        <p class="id">${num}</p>
        <h2>${esc(d.pokemon)}</h2>
        <div class="types">${tipos.map(t => `<span class="type" style="background:${COR[t] || '#666'}">${TIPO[t] || esc(t)}</span>`).join('')}</div>
        ${genus ? `<p class="genus">${esc(genus)}</p>` : ''}
      </div>
    </div>
    <div class="facts">
      <div class="fact"><small>Altura</small><b>${(p.height / 10).toFixed(1)} m</b></div>
      <div class="fact"><small>Peso</small><b>${(p.weight / 10).toFixed(1)} kg</b></div>
      <div class="fact wide"><small>Habilidades</small><b>${esc(hab)}</b></div>
    </div>
    ${flav ? `<p class="desc">“${esc(flav)}”<small>Descrição oficial, em inglês</small></p>` : ''}
    <div class="stats">${stats}</div>
    ${confBlock(d)}`;
}

// Troca o frame congelado pelo frame EXATO que o ESP32 analisou
async function showFrame(){
  try {
    const img = new Image();
    await new Promise((ok, fail) => { img.onload = ok; img.onerror = fail; img.src = '/last.jpg?t=' + Date.now(); });
    cv.width = img.naturalWidth; cv.height = img.naturalHeight;
    cv.getContext('2d').drawImage(img, 0, 0);
  } catch (e) {}
}

// Desenha a caixa (coordenadas do modelo -> pixels do canvas) e o rótulo
function drawBox(d){
  if (!d.box) return;
  const ctx = cv.getContext('2d');
  const k = cv.width / (d.size || cv.width);
  let [x1, y1, x2, y2] = d.box.map(v => v * k);
  x1 = Math.max(0, x1); y1 = Math.max(0, y1); x2 = Math.min(cv.width, x2); y2 = Math.min(cv.height, y2);
  if (x2 <= x1 || y2 <= y1) return;
  ctx.lineWidth = Math.max(2, cv.width / 90);
  ctx.strokeStyle = '#ef4444';
  ctx.shadowColor = 'rgba(0,0,0,.7)'; ctx.shadowBlur = 4;
  ctx.strokeRect(x1, y1, x2 - x1, y2 - y1);
  ctx.shadowBlur = 0;
  const label = `${d.pokemon} ${Math.round(d.conf * 100)}%`;
  const fs = Math.max(11, Math.round(cv.width / 22));
  ctx.font = `700 ${fs}px "Courier New", monospace`;
  const tw = ctx.measureText(label).width + 10, th = fs + 8;
  const ly = (y1 - th >= 0) ? y1 - th : y1;
  ctx.fillStyle = '#ef4444'; ctx.fillRect(x1, ly, tw, th);
  ctx.fillStyle = '#fff'; ctx.textBaseline = 'middle'; ctx.fillText(label, x1 + 5, ly + th / 2);
}

async function analisar(){
  if (mode === 'busy') return;
  if (mode === 'frozen') { lcd.innerHTML = '<p class="hint">Aponte a câmera pra um Pokémon e toque em <b>Analisar</b>.</p>'; startLive(); return; }

  mode = 'busy'; btn.disabled = true;

  // 1) congela o último frame no canvas
  try {
    cv.width = cam.naturalWidth || 240; cv.height = cam.naturalHeight || 240;
    cv.getContext('2d').drawImage(cam, 0, 0, cv.width, cv.height);
  } catch (e) {}
  cam.style.display = 'none'; cv.style.display = 'block';

  // 2) fecha o stream: libera a câmera e a CPU do ESP32 para a inferência
  cam.src = BLANK;
  screen.classList.add('busy');
  setStatus('Analisando', 'busy');
  lcd.innerHTML = '<p class="hint dots">Procurando o Pokémon</p>';

  try {
    await sleep(200);
    const d = await getJSON('/infer', 20000);
    screen.classList.remove('busy');
    await showFrame();
    if (d.found) drawBox(d);

    if (!d.found) {
      lcd.innerHTML = `<p class="hint">Não achei nenhum Pokémon. Chegue mais perto ou melhore a luz e tente de novo.</p>${d.ms ? `<div class="conf">Análise feita em ${d.ms} ms</div>` : ''}`;
    } else {
      renderBasic(d, null);
      try {
        renderFull(d, await getPoke(toSlug(d.pokemon)));
      } catch (e) {
        renderBasic(d, 'Não consegui carregar os dados da PokéAPI. Verifique se este aparelho está com internet.');
      }
    }
  } catch (err) {
    screen.classList.remove('busy');
    lcd.innerHTML = `<p class="hint">Deu erro na análise (${esc(err.message)}). Toque em <b>Nova análise</b> e tente de novo.</p>`;
  }

  mode = 'frozen';
  btn.textContent = 'Nova análise'; btn.classList.add('again'); btn.disabled = false;
  setStatus('Resultado', 'frozen');
}

btn.addEventListener('click', analisar);
startLive();
</script>
</body>
</html>)rawliteral";

// =========================================================================
// 🌍 HANDLERS HTTP
// =========================================================================

// "/" → página da Pokédex
static esp_err_t index_handler(httpd_req_t *req) {
    httpd_resp_set_type(req, "text/html; charset=utf-8");
    return httpd_resp_send(req, INDEX_HTML, sizeof(INDEX_HTML) - 1);
}

// "/infer" → captura um frame, roda o YOLO e devolve JSON
static esp_err_t infer_handler(httpd_req_t *req) {
    if (!g_model || !g_processor) {
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Modelo nao carregado");
    }

    // Pega a câmera (espera até 3 s caso o stream ainda esteja terminando)
    if (xSemaphoreTake(g_cam_mutex, pdMS_TO_TICKS(3000)) != pdTRUE) {
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Camera ocupada");
    }

    int64_t t0 = esp_timer_get_time();

    camera_fb_t *fb = esp_camera_fb_get();
    if (!fb) {
        xSemaphoreGive(g_cam_mutex);
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Falha ao capturar frame");
    }

    // Guarda uma cópia do frame analisado: a página desenha a caixa em cima dele (/last.jpg)
    if (fb->len > g_last_cap) {
        uint8_t *nb = (uint8_t *)heap_caps_realloc(g_last_jpg, fb->len, MALLOC_CAP_SPIRAM);
        if (nb) { g_last_jpg = nb; g_last_cap = fb->len; }
    }
    if (g_last_jpg && fb->len <= g_last_cap) {
        memcpy(g_last_jpg, fb->buf, fb->len);
        g_last_len = fb->len;
    } else {
        g_last_len = 0;
    }

    auto img = g_processor->decode_jpeg(fb->buf, fb->len);
    esp_camera_fb_return(fb);          // libera o buffer da câmera o quanto antes
    xSemaphoreGive(g_cam_mutex);

    if (img.data == nullptr) {
        return httpd_resp_send_err(req, HTTPD_500_INTERNAL_SERVER_ERROR, "Falha ao decodificar JPEG");
    }

    g_processor->preprocess(img);
    g_model->run();
    auto results = g_processor->postprocess(g_model->get_outputs());

    // Converte as saídas do YOLO26 para o módulo independente de seleção.
    std::vector<pokedex::DetectionCandidate> candidates;
    candidates.reserve(results.size());
    for (const auto &res : results) {
        pokedex::DetectionCandidate candidate{};
        candidate.score = res.score;
        candidate.category = res.category;
        for (int i = 0; i < 4; ++i) {
            candidate.box[i] = res.box[i];
        }
        candidates.push_back(candidate);
    }

    pokedex::SelectedDetection selected{};
    const int pokemon_class_count =
        static_cast<int>(sizeof(pokemon_classes) / sizeof(pokemon_classes[0]));
    const bool pokemon_found = pokedex::select_best_detection(
        candidates.data(), candidates.size(), pokemon_class_count,
        SCORE_MINIMO, &selected);

    const float melhor_score = pokemon_found ? selected.score : 0.0f;
    const int melhor_categoria = pokemon_found ? selected.category : -1;
    const int *box = selected.box;

    heap_caps_free(img.data);          // evita memory leak na PSRAM

    int ms = (int)((esp_timer_get_time() - t0) / 1000);

    char json[256];
    if (pokemon_found) {
        snprintf(json, sizeof(json),
                 "{\"found\":true,\"pokemon\":\"%s\",\"cls\":%d,\"conf\":%.2f,\"ms\":%d,"
                 "\"box\":[%d,%d,%d,%d],\"size\":%d}",
                 current_classes[melhor_categoria], melhor_categoria, melhor_score, ms,
                 box[0], box[1], box[2], box[3], MODEL_INPUT_SIZE);
    } else {
        snprintf(json, sizeof(json),
                 "{\"found\":false,\"pokemon\":\"\",\"cls\":-1,\"conf\":0.0,\"ms\":%d}", ms);
    }
    ESP_LOGI(TAG, "Inferencia: %s", json);

    httpd_resp_set_type(req, "application/json");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, json, HTTPD_RESP_USE_STRLEN);
}

// "/last.jpg" → o frame exato que a última inferência analisou
static esp_err_t last_handler(httpd_req_t *req) {
    if (!g_last_jpg || g_last_len == 0) {
        return httpd_resp_send_err(req, HTTPD_404_NOT_FOUND, "Sem captura");
    }
    httpd_resp_set_type(req, "image/jpeg");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");
    return httpd_resp_send(req, (const char *)g_last_jpg, g_last_len);
}

// "/stream" (porta 81) → MJPEG
#define PART_BOUNDARY "pokedexframe"
static const char *STREAM_CONTENT_TYPE = "multipart/x-mixed-replace;boundary=" PART_BOUNDARY;
static const char *STREAM_BOUNDARY = "\r\n--" PART_BOUNDARY "\r\n";
static const char *STREAM_PART = "Content-Type: image/jpeg\r\nContent-Length: %u\r\n\r\n";

static esp_err_t stream_handler(httpd_req_t *req) {
    esp_err_t res = httpd_resp_set_type(req, STREAM_CONTENT_TYPE);
    if (res != ESP_OK) return res;
    httpd_resp_set_hdr(req, "Access-Control-Allow-Origin", "*");
    httpd_resp_set_hdr(req, "Cache-Control", "no-store");

    char part_buf[64];
    int falhas = 0;

    while (true) {
        if (xSemaphoreTake(g_cam_mutex, pdMS_TO_TICKS(1000)) != pdTRUE) continue;

        camera_fb_t *fb = esp_camera_fb_get();
        if (!fb) {
            xSemaphoreGive(g_cam_mutex);
            ESP_LOGE(TAG, "Falha na captura do stream");
            if (++falhas > 10) { res = ESP_FAIL; break; }
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }
        falhas = 0;

        res = httpd_resp_send_chunk(req, STREAM_BOUNDARY, strlen(STREAM_BOUNDARY));
        if (res == ESP_OK) {
            size_t hlen = snprintf(part_buf, sizeof(part_buf), STREAM_PART, (unsigned)fb->len);
            res = httpd_resp_send_chunk(req, part_buf, hlen);
        }
        if (res == ESP_OK) {
            res = httpd_resp_send_chunk(req, (const char *)fb->buf, fb->len);
        }

        esp_camera_fb_return(fb);
        xSemaphoreGive(g_cam_mutex);

        if (res != ESP_OK) break;      // o navegador fechou a conexão (ex.: clicou em Analisar)
        vTaskDelay(pdMS_TO_TICKS(30)); // ~30 fps no máximo; também dá chance ao /infer pegar a câmera
    }
    return res;
}

static void register_uri(httpd_handle_t server, const char *uri, esp_err_t (*handler)(httpd_req_t *)) {
    httpd_uri_t u = {};
    u.uri = uri;
    u.method = HTTP_GET;
    u.handler = handler;
    u.user_ctx = NULL;
    httpd_register_uri_handler(server, &u);
}

static void start_webservers(void) {
    // Servidor principal (porta 80): página + inferência
    httpd_config_t cfg = HTTPD_DEFAULT_CONFIG();
    cfg.server_port = 80;
    cfg.stack_size = 16384;        // a inferência roda dentro do handler: precisa de pilha folgada
    cfg.max_open_sockets = 3;
    cfg.max_uri_handlers = 4;
    cfg.lru_purge_enable = true;

    httpd_handle_t main_server = NULL;
    if (httpd_start(&main_server, &cfg) == ESP_OK) {
        register_uri(main_server, "/", index_handler);
        register_uri(main_server, "/infer", infer_handler);
        register_uri(main_server, "/last.jpg", last_handler);
        ESP_LOGI(TAG, "Servidor HTTP (pagina, /infer, /last.jpg) na porta 80");
    } else {
        ESP_LOGE(TAG, "Falha ao iniciar servidor da porta 80");
    }

    // Servidor do stream (porta 81): separado, porque o /stream nunca "termina"
    // e o httpd atende uma requisição por vez em cada instância.
    httpd_config_t scfg = HTTPD_DEFAULT_CONFIG();
    scfg.server_port = 81;
    scfg.ctrl_port = cfg.ctrl_port + 1;
    scfg.stack_size = 8192;
    scfg.max_open_sockets = 2;
    scfg.max_uri_handlers = 2;
    scfg.lru_purge_enable = true;

    httpd_handle_t stream_server = NULL;
    if (httpd_start(&stream_server, &scfg) == ESP_OK) {
        register_uri(stream_server, "/stream", stream_handler);
        ESP_LOGI(TAG, "Servidor de stream (/stream) na porta 81");
    } else {
        ESP_LOGE(TAG, "Falha ao iniciar servidor da porta 81");
    }
}

// =========================================================================
// 🚀 INICIALIZAÇÃO
// =========================================================================
extern "C" void app_main(void) {
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    g_cam_mutex = xSemaphoreCreateMutex();

    init_wifi();
    init_camera();

    // Modelo e processador ficam vivos durante todo o programa
    g_model = new dl::Model((const char *)model_binary_start, fbs::MODEL_LOCATION_IN_FLASH_RODATA, 0,
                            dl::MEMORY_MANAGER_GREEDY, nullptr, true);
    g_processor = new YOLO26(g_model, YOLO_TARGET_K, YOLO_CONF_THRESH, current_classes);

    start_webservers();

    // Os servidores HTTP rodam em tasks próprias; a task principal só dorme.
    while (true) {
        vTaskDelay(pdMS_TO_TICKS(10000));
    }
}
