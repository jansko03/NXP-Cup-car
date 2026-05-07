# Autonomní vozidlo na podvozku RC modelu autíčka pre NXP CUP

Firmware autonómneho vozidla sledujúceho čiaru pre súťaž **NXP CUP**, napísaný v jazyku C/C++ pre vývojovú dosku **NXP FRDM-KL27Z** (ARM Cortex-M0+, 48 MHz, 64 KB Flash, 16 KB SRAM).

Vozidlo je postavené na podvozku RC modelu autíčka. Na navigáciu po dráhe využíva lineárnu kameru TSL1401 (128 pixelov), PID regulátor pre riadenie, servomotor pre zatáčanie a externú senzorickú dosku pripojenú cez SPI pre meranie vzdialenosti a detekciu stopovej čiary.

---

## Obsah

1. [Požiadavky](#požiadavky)
2. [Hardvérové zapojenie](#hardvérové-zapojenie)
3. [Zostavenie projektu (build)](#zostavenie-projektu-build)
4. [Nahratie firmware](#nahratie-firmware)
5. [Obsluha robota](#obsluha-robota)
6. [Ladiaca konzola (UART)](#ladiaca-konzola-uart)
7. [Štruktúra projektu](#štruktúra-projektu)

---

## Požiadavky

### Hardvér
- Vývojová doska **NXP FRDM-KL27Z**
- Lineárna kamera **TSL1401** (128-pixel, 3.3 V)
- Servomotor (standardný RC, 50 Hz PWM)
- 2× motor s ESC (elektronický regulátor otáčok, 400 Hz PWM)
- **Senzorická doska** (externý SPI modul — viď poznámka nižšie)
- Napájanie: batéria pre motory + USB/5V pre vývojovú dosku

> **Poznámka k senzorickej doske:** Senzorická doska je samostatné zariadenie programované druhým projektom (tiež v MCUXpresso IDE). Musí byť naprogramovaná a funkčná pred spustením tohto firmvéru, pretože robot čaká na SPI komunikáciu pre detekciu vzdialenosti a stopovej čiary.

### Softvér
- **MCUXpresso IDE** (verzia 24.x)
- **MCUXpresso SDK pre MKL27Z644** — Help → Welcome → Download and Install SDKs → vyhľadajte KL27Z a nainštalujte SDK
- J-Link / CMSIS-DAP debugger (integrovaný na FRDM-KL27Z)

---

## Hardvérové zapojenie

Všetky piny sú 3.3 V logika (MCU napájanie VDD = 3.3 V).

### Konektory FRDM-KL27Z

Doska používa Arduino-kompatibilné konektory J1–J4. Nižšie sú uvedené označenia pinov aj fyzické označenia na doske.

---

### Lineárna kamera TSL1401

| Signál TSL1401 | Pin MCU | Konektor | Popis |
|----------------|---------|----------|-------|
| AO (Analog Out) | PTE16 | J4 / A0 | Analógový výstup — 12-bit ADC (ADC0_SE1) |
| CLK | PTA12 | J1 / D2 | Hodinový signál 60 kHz (TPM1) |
| SI (Serial Input) | PTA12 | J1 / D2 | SI impulz — zdieľaný pin, prepínaný firmvérom |
| VDD | 3.3 V | — | Napájanie senzora |
| GND | GND | — | Zem |

> CLK a SI sú na tom istom pine (PTA12). Firmvér prepína medzi TPM (PWM výstup pre CLK) a GPIO (pre SI impulz) počas obsluhy prerušenia.

---

### Servomotor (riadenie smeru)

| Signál | Pin MCU | Konektor | Popis |
|--------|---------|----------|-------|
| PWM | PTB2 | J1 / pin 15 | 50 Hz |
| VDD | 7 V (externé) | — |  |
| GND | GND | — | Spoločná zem |

---

### Motory (ESC — elektronický regulátor otáčok)

| Signál | Pin MCU | Konektor | Popis |
|--------|---------|----------|-------|
| Ľavý motor PWM | PTE25 | J1 / D3 | 400 Hz, TPM0_CH1 |
| Pravý motor PWM | PTD2 | J1 / pin 5 | 400 Hz, TPM0_CH2 |


---

### Senzorická doska (externé SPI zariadenie)

| Signál | Pin MCU | Konektor | Popis |
|--------|---------|----------|-------|
| SCK | PTC5 | J2 / D13 | SPI hodinový signál, 500 kHz |
| MOSI | PTC6 | J2 / D11 | Dáta z MCU → senzorickú dosku |
| MISO | PTC7 | J2 / D12 | Dáta zo senzorickej dosky → MCU |
| CS | PTC4 | — | Chip select (SPI0_PCS0) |
| VDD | 3.3 V | — | Napájanie |
| GND | GND | — | Zem |

**Formát SPI rámca (5 bajtov):**

| Bajt | Obsah | Popis |
|------|-------|-------|
| 0 | `0xAB` | Synchronizačný bajt |
| 1 | DIST_LOW | Vzdialenosť [7:0] v mm |
| 2 | DIST_HIGH | Vzdialenosť [15:8] v mm |
| 3 | STATUS | Nenulová = detekovaná stopová čiara |
| 4 | CRC | XOR kontrolný súčet (DIST_LOW ^ DIST_HIGH ^ STATUS) |

---

### Ladiaci UART (konzola)

| Signál | Pin MCU | Konektor | Popis |
|--------|---------|----------|-------|
| RX | PTA1 | J1 / D0 |  |
| TX | PTA2 | J1 / D1 |  |

> Na FRDM-KL27Z je UART prevedený cez USB-UART bridge (OpenSDA). Stačí pripojiť USB kábel a na PC sa objaví COM port.

---

### Tlačidlá a LED diódy (na doske)

| Funkcia | Pin MCU | Konektor |
|---------|---------|----------|
| SW3 — Tlačidlo 1 (štart/stop) | PTC1 |  |
| SW1 — Tlačidlo 2 (režim) | PTA4 |  |
| LED červená | PTB18 | — |
| LED zelená | PTB19 | — |
| LED modrá | PTA13 | — |
| Reflektor (svetlo) | PTE24 | J1 / D5 |

---

## Zostavenie projektu v MCUXpresso IDE (build)

1. Nainštalujte **MCUXpresso SDK pre FRDM-KL27Z**: `Help → Welcome → Download and Install SDKs` → vyhľadajte `KL27Z` a nainštalujte SDK
2. Otvorte **MCUXpresso IDE**
3. Importujte projekt: `File → Open Projects from File System` → vyberte koreňový priečinok `main_board`
4. Vyberte konfiguráciu `Debug`
5. Kliknite na **Build** (kladivo) alebo `Project → Build Project`
6. Výstupný súbor: `Debug/main_board.axf`



## Nahratie firmware

### Cez MCUXpresso IDE (J-Link / CMSIS-DAP)

1. Pripojte FRDM-KL27Z k počítaču cez USB (OpenSDA port)
2. Kliknite na `Debug` (zelené ladenie) alebo `Run → Debug As → PEMicro probes`
3. MCUXpresso automaticky nahrá a spustí program

---

## Obsluha robota

### Stavový stroj (7 stavov)

```
IDLE → START_RUNNING → RUNNING → ARMING → STOPPING → STOPPED
  ↑                                                       |
  └───────────────────────────────────────────────────────┘
```

| Stav | Popis | LED |
|------|-------|-----|
| IDLE | Čaká na tlačidlo, zobrazuje režim | podľa režimu |
| START_RUNNING | Inicializácia motorov | zelená |
| RUNNING | Aktívne sledovanie čiary (PID) | zelená |
| ARMING | Monitorovanie stopovej čiary (po 4 s) | žltá |
| STOPPING | Spomalenie, zastavenie podľa vzdialenosti | červená |
| STOPPED | Zaparkovaný, čaká na ďalší beh | červená |
| DEBUG | Podrezim: kamera, senzory, servo, kalibrácia | modrá |

### Tlačidlá

| Tlačidlo | Funkcia |
|----------|---------|
| **SW3** (PTC1) — Tlačidlo 1 | V stave IDLE: spustí beh (alebo vstúpi do DEBUG podrezimu); počas behu: zastaví robota |
| **SW1** (PTA4) — Tlačidlo 2 | Cykluje režimy: BEAST → FAST → SAFE → DEBUG |

### Rýchlostné režimy

| Režim | Normálne režim | Rýchle režim | 
|-------|-------------|------------|
| BEAST | 30 | 45 | 
| FAST | 25 | 40 | 
| SAFE | 22 | 35 | 

Každý režim mení aj parametre PID regulátora a rozdiel parametrov PID je aj pre rýchli a normálny režim..

---

## Ladiaca konzola (UART)

Pripojte sa k virtuálnemu COM portu FRDM-KL27Z: **115 200 baud, 8N1**.

Cez konzolu je možné sledovať výstup senzorov (závisí od ladiaceho podrezimu v stave DEBUG).

**DEBUG režim** sa aktivuje nastavením režimu na DEBUG (SW1) a stlačením SW3. K dispozícii sú podrežimy:

| Podrežim | Popis |
|----------|-------|
| CAMERA | Výpis surových a spracovaných pixelových dát cez UART |
| SENSORS | Výpis vzdialenosti a príznaku detekcie čiary zo senzorickej dosky |
| SERVO | Sledovanie čiary servomotorom bez pohonu motorov, výpis PID výstupu a uhla serva cez UART |
| SERVO_QUIET | Rovnaké správanie ako SERVO bez výpisov cez UART |
| CALIBRATE | Kalibrácia expozície kamery na bielom povrchu |

---

## Štruktúra projektu

### Aplikačné moduly (`source/`) — vytvorené mnou

| Súbor | Účel |
|-------|------|
| `main.c` | Vstupný bod, inicializácia HW, hlavná slučka |
| `robot.c/.h` | Stavový automat, tlačidlá, LED signalizácia |
| `steering.c/.h` | PID sledovanie dráhy, prepínanie rýchlostných módov |
| `pid.c/.h` | PID regulátor |
| `motors.c/.h` | PWM ovládanie trakčných motorov (TPM0) |
| `servo.c/.h` | PWM ovládanie servomotora (TPM2) |
| `tsl1401_hw.c/.h` | ADC+DMA+TPM akvizícia z kamery TSL1401 |
| `tsl1401_image.c/.h` | Spracovanie snímky, detekcia hrán čiary |
| `sensor_board.c/.h` | SPI komunikácia so senzorovou doskou |
| `tick.c/.h` | Meranie času |
| `led.h` | Inline funkcie pre RGB LED a prídavné LED osvetlenie |

### Adresárová štruktúra

```
main_board/
├── source/               Aplikačný kód — vytvorený mnou (viď tabuľka vyššie)
├── board/                Generované MCUXpresso Config Tools — konfigurácia pinov a hodín
├── CMSIS/                Generované MCUXpresso  
├── component/            Generované MCUXpresso 
├── device/               Generované MCUXpresso 
├── drivers/              Generované MCUXpresso — FSL periférne ovládače 
├── startup/              Generované MCUXpresso 
├── utilities/            Generované MCUXpresso 
├── Debug/                Debug build výstup (Makefile + .axf)
├── Release/              Release build výstup
└── README.md             Tento súbor
```

---

## Autor

Ján Skovajsa — Bakalárska práca, 2025/2026
