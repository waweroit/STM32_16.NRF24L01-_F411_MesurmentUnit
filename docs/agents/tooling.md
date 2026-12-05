# Narzędzia i weryfikacja

MesurmentUnit to projekt STM32CubeIDE w C z FreeRTOS i CMSIS-RTOS2. Plik `.ioc` deklaruje STM32CubeMX 6.18.1 i pakiet STM32Cube FW_F4 V1.28.3.

| Narzędzie | Sprawdzone środowisko lub dostęp |
| --- | --- |
| Platforma | Windows, PowerShell, Python 3.14.4 |
| Kompilator | GNU Tools for STM32 14.3.rel1, GCC 14.3.1, z instalacji STM32CubeIDE w `C:/ST` |
| GNU Make | 4.4.1_st_20260330-0700, wersja z instalacji STM32CubeIDE |
| GitHub | Odczyt przez konektor i publiczne API. Uprawnień zapisu nie weryfikowano. |

Projekt korzysta z konfiguracji Debug i plików wygenerowanych przez CubeIDE. Do uruchomienia poniższych poleceń w PowerShellu użyj `make` i `arm-none-eabi-*` z katalogów `tools/bin` wtyczek STM32CubeIDE. Sprawdzono pełną kompilację i linkowanie celu ELF oraz odczyt ELF przez `size` i `objdump` na tymczasowej kopii kodu z Git.

```powershell
make -C Debug -B -j4 'STM32_16.NRF24L01 _F411_MesurmentUnit.elf'
arm-none-eabi-size 'Debug/STM32_16.NRF24L01 _F411_MesurmentUnit.elf'
arm-none-eabi-objdump -h -S 'Debug/STM32_16.NRF24L01 _F411_MesurmentUnit.elf'
git diff --check
```

W tym PowerShellu `make -C Debug all` potyka się o spację w nazwie ELF w dodatkowych poleceniach `size` i `objdump`. Można zbudować bezpośrednio cel ELF i podać narzędziom pełną nazwę w cudzysłowie, jak powyżej. Po świeżym checkoutcie zaimportuj istniejący projekt do STM32CubeIDE i zbuduj konfigurację Debug. CubeIDE odtworzy `Debug/` i makefile z lokalną ścieżką do linkera. Git ignoruje ten katalog. Odtworzenie katalogu i pełny build sprawdzono w CubeIDE na czystej kopii bez `Debug/`.

Repozytorium nie dostarcza osobnego skryptu testów ani lintera. Build sprawdza kompilację i linkowanie. Odczyty I²C, jednostki i cztery typy raportów w logu Root, komunikację nRF24L01, wybudzanie RTC i pobór prądu w STOP sprawdzaj na sprzęcie. Przed wgraniem sprawdź płytkę oraz ścieżkę ELF w konfiguracji debugowania CubeIDE.
