# Docker Development Environment

This directory contains the Docker and Docker Compose environment configured for developing, compiling, testing, and flashing the Andino firmware.

The Docker environment pre-installs Python 3, GCC, G++, Make, PlatformIO Core, and essential USB tools (udev, libusb) to make firmware development seamless without needing to install anything on your host machine except Docker.

---

## Directory Layout

- **`Dockerfile`**: Reusable environment container image definition.
- **`docker-bake.hcl`**: Docker Bake configuration that builds the image.
- **`requirements.txt`**: Pinned versions of the Python packages installed in the image.
- **`compose.yaml`**: Docker Compose configuration referencing `Dockerfile` and setting up volume mappings, the PlatformIO cache and USB passthrough.

---

## Prerequisites

- [Docker](https://docs.docker.com/get-docker/)
- [Docker Compose](https://docs.docker.com/compose/install/) and [Buildx](https://docs.docker.com/build/install-buildx/) (the official Docker packages include them)

---

## Quick Start

Execute all the commands in this document from the **`andino_firmware`** directory (the parent of this one).

### 1. Build the Docker Image
To build the development environment image:
```bash
docker buildx bake -f docker/docker-bake.hcl
```

### 2. Compile the Firmware
To build the firmware target `Arduino Uno` inside the container:
```bash
docker compose -f docker/compose.yaml run --rm firmware pio run -e uno
```

To build the firmware target `Arduino Nano` inside the container:
```bash
docker compose -f docker/compose.yaml run --rm firmware pio run -e nanoatmega328
```

To build the firmware target `STM32 Blue Pill` inside the container:
```bash
docker compose -f docker/compose.yaml run --rm firmware pio run -e bluepill_f103c8
```

To build all the targets (the first build of a target downloads its toolchain, which is about 1.8 GB for the STM32):
```bash
docker compose -f docker/compose.yaml run --rm firmware pio run
```

### 3. Run Native Unit Tests
To compile and execute the native unit tests (they are built with AddressSanitizer and UndefinedBehaviorSanitizer enabled):
```bash
docker compose -f docker/compose.yaml run --rm firmware pio test -e desktop
```

### 4. Run Static Code Analysis
To run the static code analysis checks (Cppcheck) on the firmware sources:
```bash
docker compose -f docker/compose.yaml run --rm firmware pio check
```

### 5. Interactive Shell
To launch an interactive bash shell inside the development container:
```bash
docker compose -f docker/compose.yaml run --rm firmware
```
From here you can execute any `pio` commands, run linting tools, or inspect files.

---

## Flashing the Microcontroller (USB Passthrough)

The Docker Compose configuration is set up with:
- `privileged: true`
- `/dev:/dev` mount
- `network_mode: host`

This allows the container full access to USB devices connected to the host machine. To upload/flash your firmware to the board:

1. Connect the board to your host machine's USB port. The Blue Pill is flashed through an ST-Link programmer connected to its SWD header, so connect the ST-Link instead.
2. Check that the board is detected (the Arduino boards usually show up as `/dev/ttyUSB0` or `/dev/ttyACM0`, while the ST-Link doesn't have a serial port):
   ```bash
   docker compose -f docker/compose.yaml run --rm firmware pio device list
   ```
3. Run the upload command:
   ```bash
   # Arduino Uno
   docker compose -f docker/compose.yaml run --rm firmware pio run -e uno --target upload

   # Arduino Nano
   docker compose -f docker/compose.yaml run --rm firmware pio run -e nanoatmega328 --target upload

   # STM32 Blue Pill (with an ST-Link)
   docker compose -f docker/compose.yaml run --rm firmware pio run -e bluepill_f103c8 --target upload
   ```

The serial port of the Blue Pill is its own USB port (USB CDC). Once the firmware is flashed, connect it to the host with a second USB cable (the ST-Link is only needed to flash it), and it shows up as a serial port, usually `/dev/ttyACM0`.

---

## Talking to the Firmware (Serial Monitor)

With the firmware flashed, you can open a serial connection to the board (115200 baud, as configured in `platformio.ini`) to send the firmware commands described in the [firmware README](../README.md#serial-interface):
```bash
docker compose -f docker/compose.yaml run --rm firmware pio device monitor
```

Press `Ctrl+C` to exit the monitor.

---

## Code Coverage Report

The unit tests are instrumented to measure the code coverage of the firmware (the `app` and `drivers` code, which is the one that runs on the desktop). Run the tests from a clean build, because the coverage data accumulates between runs, and then generate the report:
```bash
docker compose -f docker/compose.yaml run --rm firmware pio run -e desktop -t clean
docker compose -f docker/compose.yaml run --rm firmware pio test -e desktop
docker compose -f docker/compose.yaml run --rm firmware scripts/coverage.sh
```

It prints the summary, and writes the HTML report (`coverage/index.html`, which you can open in any browser), the Cobertura XML report and a markdown summary in the `coverage` directory. The CI generates the same report, which you can download as the `coverage-report` artifact of the run, and shows the summary in the summary of the run.

---

## PlatformIO Cache

The PlatformIO packages (platforms, toolchains and libraries) are stored in a named Docker volume, `andino_firmware_pio_cache`, so they are downloaded only once and survive the removal of the container. The project directory is mounted as the container's working directory, so the build output (`.pio/`) is created in your host's `andino_firmware` directory, owned by your user.

To start from scratch (e.g. to fix a corrupted package cache), remove the volume and the image:
```bash
docker compose -f docker/compose.yaml down --volumes
docker image rm andino-firmware:latest
```
