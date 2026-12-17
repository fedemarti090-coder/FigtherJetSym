# FigtherJetSym

Prototipo di simulatore di volo sviluppato in C++20 e Vulkan. Include una modalità arcade e una modalità aerodinamica 3-DOF con atmosfera ISA e integrazione RK4.

![Schermata del simulatore](doc/img/img-4.png)

## Requisiti

- Windows
- CMake 3.20 o superiore
- Vulkan SDK

## Compilazione ed esecuzione

Dalla cartella del progetto:

```powershell
cmake -S . -B build
cmake --build build --parallel
.\build\FigtherJetSym.exe
```

## Comandi

- **Mouse**: controlla l’assetto
- **W / S**: accelera e frena in modalità arcade; regolano la manetta in modalità aerodinamica
- **M**: alterna le modalità di volo
- **R**: resetta la simulazione
