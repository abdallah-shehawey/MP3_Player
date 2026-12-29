# STM32 MP3 Player

A two-microcontroller audio player project written in embedded C. An STM32F446 controls playback and accepts push-button or infrared commands; an STM32F401 receives playback state changes over UART and displays pre-rendered images on an SPI TFT.

Despite the project name, the firmware plays **raw audio samples compiled into C headers**. It does not include an MP3 decoder or read audio files from a storage device.

## How it works

```text
Buttons / IR receiver ──> STM32F446 master ── PC0–PC7 ──> external DAC / audio circuit
                                   │
                                   └── UART ──> STM32F401 display controller ── SPI ──> TFT
```

- The master outputs 8-bit samples on PC0–PC7, with a nominal 232 µs delay between samples (about 4.3 kHz, before software overhead).
- Two sample arrays, `son1_raw` and `son2_raw`, are selected using next and previous. Playback starts paused and repeats the selected array while playing.
- Three active-low buttons and an IR receiver control the player. The IR command values in the firmware are 64 (next), 67 (pause/resume), and 68 (previous).
- The display controller receives a single character for each action and switches between pre-rendered images for the two tracks and play/pause states.

## Hardware and connections

The project configurations target an **STM32F446RE** master (NUCLEO-F446RE) and an **STM32F401CC** display controller. You will also need an SPI TFT compatible with the included display driver, an IR receiver and matching remote if using infrared control, three push buttons, and a suitable external digital-to-analog and audio output circuit. The repository does not include a complete schematic or specify the DAC and TFT module models; check the hardware before wiring or powering it.

### Master: STM32F446RE

| Pin | Function |
| --- | --- |
| PC0–PC7 | 8-bit parallel audio sample output |
| PC9 | IR receiver input |
| PC10 | Next button |
| PC11 | Pause/resume button |
| PC12 | Previous button |
| PB10 | USART3 TX to display controller |

The button inputs use internal pull-ups and falling-edge interrupts; connect each button between its input and ground. The IR input also enables a pull-up.

### Display controller: STM32F401CC

| Pin | Function |
| --- | --- |
| PA3 | USART2 RX from master PB10 |
| PA0 | TFT reset |
| PA1 | TFT data/command (A0) |
| PA5 | SPI1 clock |
| PA7 | SPI1 MOSI |

Connect the boards' grounds together. PA4 and PA6 are also configured for SPI1, but the driver uses software NSS; the repository does not establish a complete TFT chip-select wiring arrangement. Check your display's requirements. UART is configured for **9600 baud, 8 data bits, no parity, one stop bit**; communication used here is master to display only.

| UART byte | Action |
| --- | --- |
| `1` | Next track |
| `2` | Toggle play/pause |
| `3` | Previous track |

## Build and program

1. Install STM32CubeIDE with its STM32 ARM GCC toolchain and connect a compatible programmer/debugger to each board.
2. Clone the repository:

   ```sh
   git clone https://github.com/abdallah-shehawey/MP3_Player.git
   ```

3. In STM32CubeIDE, choose **File → Import → Existing Projects into Workspace** and import the projects in `MP3_Player_Master` and `MP3_Player_Slave`.
4. Build each project using its Debug configuration, then flash the master build to the STM32F446RE and the slave build to the STM32F401CC. Check the target and debugger settings for your boards before flashing.
5. Wire the hardware, power both boards, and press pause/resume to start playback.

## Project layout

```text
MP3_Player_Master/    Playback, button and IR handling, UART transmitter
  Inc/song*.h         Compiled-in audio sample arrays
  Inc/, Src/          Peripheral drivers and application code
MP3_Player_Slave/     UART receiver and SPI TFT display firmware
  Inc/TFT_Image.h     Pre-rendered display images
  Inc/, Src/          Peripheral drivers and application code
```

Both projects include STM32CubeIDE configuration, startup code, and linker scripts. The peripheral drivers cover GPIO, RCC, SysTick, interrupts and UART; the display project also includes SPI and TFT drivers.

## Current limitations

- Only the two arrays selected in `MP3_Player_Master/Src/main.c` are played. `song3.h` is included but is not selected by the current application.
- Next and previous both toggle between those two arrays. Pausing exits the sample loop, so resuming starts the selected array from the beginning rather than preserving its position.
- Audio samples are embedded in firmware and copied to an 18,000-byte buffer. Replacing them requires compatible 8-bit sample data that fits the buffer, followed by a rebuild and flash; the code does not convert or decode MP3 files.
- The display uses fixed image arrays rather than dynamically rendered track names. Hardware compatibility and exact audio output circuitry must be verified against the actual build.
