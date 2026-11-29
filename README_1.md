# Industrial Monitoring Node — ESP32 + FreeRTOS

A protection and monitoring node like the ones used in industrial panels. It measures load current and temperature, trips a relay on a fault, and reports over UART and MQTT. Built on ESP32 with FreeRTOS and **simulated in Wokwi**.

**Live simulation:** <add your Wokwi link>

![Over-current trip: relay de-energised, alarm LED on, OLED shows TRIPPED](overcurrent-trip.png)
*Over-current trip: the filtered current (8.76 A) exceeded the 8 A limit, the relay de-energised and the alarm LED turned on.*

## Features
- Current sampling every 100 ms with an 8-sample moving-average filter. A potentiometer on the ADC stands in for the current sensor (0–10 A).
- Temperature and humidity from a DHT22 every 2 s.
- Protection logic with a latched trip:
  - **Over-current:** filtered current above the limit for 3 samples in a row (300 ms debounce)
  - **Instant trip:** raw current above 1.5 × the limit, for short-circuit-like faults
  - **Over-temperature**
  - **Sensor failure:** no samples for 500 ms
- Fail-safe output: a trip **de-energises** the relay and lights the alarm LED.
- Reset by push-button (ISR), UART command or MQTT. The reset is refused if the fault is still present.
- SSD1306 OLED dashboard over I2C.
- UART command shell with commands `status`, `tasks`, `reset`, `set ilimit`, `set tlimit`.
- MQTT JSON telemetry every 2 s, plus remote commands.

## Architecture
```
 Pot (ADC) ─┐                                ┌─> Relay + alarm LED
 DHT22 ─────┼─> [sensor task, P3] ──Queue──> [protection task, P4]
            │      100 ms, vTaskDelayUntil         ▲  owns the relay
            │                                      │ binary semaphore
 Button ──> ISR ───────────────────────────────────┤
 UART ────> [shell task, P2] ── commands ──────────┤
 MQTT ────> [mqtt task, P1, core 0] ───────────────┘
                     shared state (mutex) ──> [display task, P1] ──> OLED
```

| Task | Priority | Core | Role |
|---|---|---|---|
| protect | 4 | 1 | Evaluates every sample and is the only task that drives the relay |
| sensor | 3 | 1 | Periodic sampling and filtering |
| shell | 2 | 1 | UART command line |
| display | 1 | 1 | OLED refresh every 250 ms |
| mqtt | 1 | 0 | WiFi/MQTT, on the other core so network delays can't block protection |

## Design decisions
- **Queue between sensor and protection tasks:** the protection task sees every sample in order and wakes only when data arrives. A receive timeout doubles as a sensor watchdog.
- **Mutex on shared state:** FreeRTOS mutexes use priority inheritance, which avoids priority inversion between the high-priority protection task and the low-priority display task.
- **Short ISR:** the ISR only debounces and gives a semaphore. All real work happens in task context, using the `FromISR` APIs.
- **Filtered vs raw current:** the filter rejects noise for normal over-current, while the instant trip uses the raw sample so a short circuit isn't delayed by the averaging.
- **One owner for the relay:** only the protection task drives it. Every other source just requests a reset, so there are no races on the output.
- **`vTaskDelayUntil`:** gives a fixed 100 ms period with no drift, unlike `vTaskDelay`.
- **Stack monitoring:** the `tasks` command prints each task's stack high-water mark and the queue overrun count.

## How to run
1. Go to wokwi.com, create a new **ESP32** project and sign in so you can save it.
2. Replace `sketch.ino` and `diagram.json` with the files from this repo.
3. Add a new file named `libraries.txt` with the contents from this repo.
4. Press ▶ and type commands in the serial monitor.

## Test cases
| # | Action | Expected |
|---|---|---|
| 1 | Pot below 50% | RUNNING, relay ON |
| 2 | Pot to ~60% (6 A > 5 A limit) | `[TRIP] OVERCURRENT` after about 300 ms |
| 3 | Press RESET with pot still high | `[RESET] refused: fault still present` |
| 4 | Lower pot, press RESET | Relay back ON |
| 5 | Pot to ~90% quickly | `[TRIP] INSTANT` |
| 6 | Click the DHT22 and set temp to 70 °C | `[TRIP] OVERTEMP` |
| 7 | `set ilimit 8` then pot to 60% | No trip |
| 8 | Publish `reset` or `status` to the cmd topic from an MQTT client | Command runs remotely |

All eight test cases passed in simulation.

![Normal operation and reset logic](running-reset-logic.png)
*Back to RUNNING after an over-temperature trip. Resets were refused while the sensor was still hot and accepted once it cooled. The `status` line confirms the new 8 A limit and that MQTT is up.*

To watch telemetry, open any MQTT web client connected to `broker.hivemq.com` and subscribe to `rakshana-imn/telemetry`.

## Possible extensions
- Modbus-style register map with CRC-16 over UART
- Settings stored in NVS so they survive a reboot
- Hardware watchdog (Task WDT) on the protection task
