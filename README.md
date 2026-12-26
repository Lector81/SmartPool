# 🏊 SmartPool

**Sterownik basenu na ESP32, zintegrowany z systemem [SUPLA](https://www.supla.org).**

![Wersja](https://img.shields.io/badge/wersja-2.0-00d151)
![Platforma](https://img.shields.io/badge/platforma-ESP32-blue)
![SUPLA](https://img.shields.io/badge/SUPLA-kompatybilny-00d151)
![Arduino](https://img.shields.io/badge/Arduino-IDE-00979D)

SmartPool steruje filtracją, dezynfekcją, ogrzewaniem solarnym i oświetleniem basenu. Obsługujesz go z aplikacji SUPLA, a szczegóły automatyki ustawiasz na stronie WWW urządzenia, bez zmian w kodzie.

## Funkcje

- **Filtracja według harmonogramu:** pompa pracuje zgodnie z programem tygodniowym termostatu.
- **Dezynfekcja zależna od pompy:** generator chloru i ozonu oraz lampa UV-C mogą włączać się i wyłączać razem z filtracją.
- **Ogrzewanie solarne:** pompa startuje i zatrzymuje się na podstawie różnicy temperatur, z minimalnym czasem pracy.
- **Mieszanie wody:** cyklicznie włącza filtrację, gdy działa ogrzewanie, a pompa filtracyjna stoi.
- **Reset generatora chloru:** wyłącza go na 10 sekund po zadanej liczbie godzin ciągłej pracy.
- **Zabezpieczenie:** jeden przełącznik blokuje wybrane urządzenia: pompę filtracyjną, generator, lampę UV-C lub ogrzewanie.
- **Powiadomienia SUPLA:** o zabezpieczeniu, filtracji i ogrzewaniu, każde włączane osobno.
- **Aktualizacja przez przeglądarkę**, bez podłączania kabla.

## Sprzęt

- płytka ESP32 z 4 MB pamięci flash i przekaźnikami wyzwalanymi stanem wysokim (projekt powstał dla płytki „ESP32 Relay X8”)
- do 4 czujników temperatury DS18B20 na wspólnej linii OneWire, z rezystorem podciągającym 4,7 kΩ
- opcjonalnie przycisk oświetlenia, zwierany do masy

### Wyprowadzenia

| GPIO | Funkcja |
|:---:|---|
| 18 | Zabezpieczenie |
| 32 | Pompa filtracyjna |
| 33 | Generator chloru i ozonu |
| 25 | Lampa UV-C |
| 26 | Pompa ogrzewania |
| 27 | Oświetlenie basenu |
| 14 | Harmonogram pompy filtracyjnej |
| 12 | Sygnalizacja: termostat włączony |
| 13 | Sygnalizacja: trwa grzanie |
| 16 | Czujniki DS18B20 (OneWire) |
| 17 | Przycisk oświetlenia |
| 23 | Dioda stanu |
| 0 | Przycisk konfiguracji SUPLA |

**Przycisk oświetlenia:** krótkie naciśnięcie przełącza światło, przytrzymanie przełącza zabezpieczenie.

> <img src="docs/ostrzezenie.svg" alt="Ostrzeżenie" height="24">
>
> Urządzenia basenowe są zasilane napięciem sieciowym i pracują w pobliżu wody. Instalację powinien wykonać uprawniony elektryk, z wyłącznikiem różnicowoprądowym i odpowiednią obudową.

## Kanały w SUPLA

| Nr | Kanał |
|:---:|---|
| 0 | Zabezpieczenie |
| 1 | Pompa filtracyjna |
| 2 | Generator chloru i ozonu |
| 3 | Lampa UV-C |
| 4 | Pompa ogrzewania |
| 5 | Oświetlenie basenu |
| 6 | Harmonogram pompy filtracyjnej |
| 7 | Termostat basenu |
| 8 | Temperatura: woda w basenie |
| 9 | Temperatura: woda w solarach |
| 10 | Temperatura: woda powrotna |
| 11 | Temperatura: powietrze |

## Instalacja

### Gotowy firmware

W katalogu [`firmware`](firmware) są dwa pliki:

| Plik | Zastosowanie |
|---|---|
| `SmartPool-v2.0-full.bin` | pierwsze wgranie kablem USB, od adresu `0x0` |
| `SmartPool-v2.0.bin` | aktualizacja przez przeglądarkę, pod adresem `/update` |

Pierwsze wgranie za pomocą [esptool](https://github.com/espressif/esptool):

```bash
esptool --chip esp32 write_flash 0x0 firmware/SmartPool-v2.0-full.bin
```

> <img src="docs/uwaga.svg" alt="Uwaga" height="24">
>
> Plik `full` nadpisuje całą pamięć, także zapisane ustawienia. Do aktualizacji działającego sterownika używaj pliku bez `full` w nazwie.

### Samodzielna kompilacja

1. Zainstaluj w Arduino IDE obsługę płytek **esp32** (projekt kompilowano na wersji 3.3.10).
2. Dodaj biblioteki **SuplaDevice**, **OneWire** i **DallasTemperature**.
3. Umieść `SmartPool.ino` i `HTTPUpdateServer.h` w katalogu o nazwie `SmartPool`.
4. Wybierz płytkę **ESP32 Dev Module** i schemat partycji **Minimal SPIFFS (1.9MB APP with OTA/128KB SPIFFS)**.
5. Skompiluj i wgraj program.

## Pierwsze uruchomienie

1. Po wgraniu urządzenie uruchomi się w trybie konfiguracji i utworzy własną sieć Wi-Fi.
2. Połącz się z tą siecią i otwórz `http://192.168.4.1`.
3. Podaj dane swojej sieci Wi-Fi oraz serwer i adres e-mail konta SUPLA.
4. Włącz w SUPLA dodawanie nowych urządzeń i zapisz ustawienia.
5. Otwórz `http://<adres-ip-urządzenia>/smartpool`, przypisz czujniki i skonfiguruj automatykę.

## Jak działa automatyka

### Harmonogram filtracji

Pompą steruje program tygodniowy kanału **Termostat basenu**. Gdy kanał **Harmonogram pompy filtracyjnej** jest włączony:

- nastawa bieżącego programu od 20 do 40°C włącza pompę
- każda inna nastawa ją wyłącza

### Ogrzewanie

Przy włączonym termostacie:

- **Start:** termostat wymaga grzania, a różnica temperatur wybranych czujników osiągnęła próg startu.
- **Stop:** woda ma zadaną temperaturę albo różnica spadła do progu zatrzymania. W obu przypadkach musi najpierw upłynąć minimalny czas pracy.

Typowe ustawienie startu to „Woda w solarach − Woda w basenie”. Przy wyłączonym termostacie pompą ogrzewania sterujesz ręcznie.

## Bezpieczeństwo sieci

Strony `/smartpool` i `/update` nie wymagają logowania. Używaj sterownika w zaufanej sieci lokalnej i nie przekierowuj do niego portów z internetu. Zdalny dostęp zapewnia aplikacja SUPLA.

## Struktura repozytorium

```
SmartPool/
├── SmartPool.ino          # główny program
├── HTTPUpdateServer.h     # strona aktualizacji firmware
├── docs/                  # grafiki do README
└── firmware/              # gotowe pliki do wgrania
```

## Zobacz też

[**SmartReef**](https://github.com/Lector81/SmartReef): sterownik akwarium morskiego dla SUPLA.

## Wsparcie projektu

SmartPool jest darmowy. Jeśli Ci się przydaje i chcesz wesprzeć jego rozwój, możesz przekazać dowolną darowiznę:

* [PayPal](https://www.paypal.com/paypalme/Lector)
* [buycoffee.to](https://buycoffee.to/lector)

Darowizna jest dobrowolna i niczego nie odblokowuje: wszystkie funkcje są dostępne dla każdego. Dziękuję!
