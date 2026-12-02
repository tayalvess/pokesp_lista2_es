# Testes unitários — seleção de detecções do PokéEsp

## Módulo testado

O módulo `main/detection_logic/` contém a lógica isolada de seleção da detecção de Pokémon com maior confiança produzida pelo YOLO26.

A aplicação continua fazendo a captura da câmera, decodificação JPEG, pré-processamento, inferência e pós-processamento como antes. Depois do pós-processamento, `app_main.cpp` converte os resultados para `DetectionCandidate` e chama `select_best_detection()`.

O módulo valida:
- ponteiros e quantidade de detecções;
- quantidade de classes;
- limite de confiança;
- confiança finita entre 0 e 1;
- índice de classe dentro do intervalo permitido;
- seleção da maior confiança;
- conversão das coordenadas da caixa para inteiros.

## Ferramentas

- C++17
- CMake
- GoogleTest 1.14.0
- CTest

O GoogleTest é baixado pelo CMake na primeira configuração. É necessário ter conexão com a internet nessa primeira execução.

## Pré-requisitos

Instale:
- C++ compiler (GCC ou Clang);
- CMake 3.16 ou superior;
- Git e conexão com a internet para baixar o GoogleTest.

## Como executar no Windows

Abra o PowerShell na pasta `examples/yolo26_detect`:

```powershell
cmake -S tests -B build-tests
cmake --build build-tests --config Release
ctest --test-dir build-tests -C Release --output-on-failure
```

## Como executar no Linux

Abra o terminal na pasta `examples/yolo26_detect`:

```bash
cmake -S tests -B build-tests
cmake --build build-tests -j
ctest --test-dir build-tests --output-on-failure
```

Ao final, o CTest informa quantos testes passaram e se algum falhou.

## Testes implementados

1. Seleciona uma detecção válida.
2. Seleciona a detecção com maior confiança.
3. Rejeita uma lista vazia.
4. Rejeita confiança abaixo de 0.25.
5. Aceita confiança exatamente igual a 0.25.
6. Aceita confiança máxima igual a 1.0.
7. Aceita a primeira classe (índice 0).
8. Aceita a última classe (índice 149).
9. Ignora índice de classe acima do intervalo.
10. Ignora índice de classe negativo.
11. Ignora confiança negativa, acima de 1.0 ou NaN.
12. Copia as coordenadas da caixa para inteiros.
13. Rejeita ponteiro de saída nulo.
14. Rejeita quantidade de classes inválida.
15. Rejeita limite de confiança inválido.

## Observação sobre o firmware

Os testes nativos verificam a lógica independente de seleção e validação. Eles não substituem a compilação do firmware ESP-IDF nem testam câmera, Wi-Fi, hardware ou a rede neural YOLO26.
