# Serial Port Data Link Protocol

A reliable file transfer application over a serial port, written in C. It implements a Stop-and-Wait data link protocol that detects corrupted frames, retransmits lost ones and discards duplicates.

Developed for the Computer Networks course (RCOM, 2026/2027) of the Bachelor in Informatics and Computing Engineering at FEUP, University of Porto.

## Features

**Link layer**

- Connection setup (`SET` / `UA`) and termination (`DISC` / `DISC` / `UA`)
- Stop-and-Wait flow control with alternating sequence numbers (0 and 1)
- Byte stuffing, so that data is never mistaken for frame delimiters
- Error detection with XOR check bytes for the header (`BCC1`) and the data (`BCC2`)
- Positive (`RR`) and negative (`REJ`) acknowledgements
- Timeout and retransmission, with a limited number of attempts
- Duplicate frame detection
- State machines to parse incoming frames byte by byte

**Application layer**

- Splits the file into data packets of up to 1000 bytes, including a 3-byte header
- Sends the file name and size in `START` and `END` control packets, encoded as TLV (type, length, value)
- Checks that the number of bytes received matches the announced file size

## How it works

```
Transmitter                      Receiver
    | ---------- SET ------------> |
    | <--------- UA -------------- |   connection open
    |                              |
    | ---------- I(0) -----------> |
    | <--------- RR(1) ----------- |   frame accepted
    | ---------- I(1) -----------> |
    | <--------- REJ(1) ---------- |   corrupted data
    | ---------- I(1) -----------> |   retransmission
    | <--------- RR(0) ----------- |
    |                              |
    | ---------- DISC -----------> |
    | <--------- DISC ------------ |
    | ---------- UA -------------> |   connection closed
```

Data frame format:

```
FLAG | A | C | BCC1 | data (stuffed) | BCC2 (stuffed) | FLAG
```

## Project structure

| Path | Description |
|---|---|
| `src/application_layer.c` | File transfer and packet handling |
| `src/link_layer.c` | Data link protocol |
| `src/serial_port.c` | Serial port interface (provided by the course) |
| `src/main.c` | Entry point and argument validation (provided by the course) |
| `cable/` | Virtual cable program for testing (provided by the course) |
| `penguin.gif` | Example file to transfer |

## Getting started

### Requirements

- Linux
- GCC and Make
- `socat`, used by the virtual cable program

### Build

```bash
mkdir -p bin
make
```

### Run

Use three terminals, in this order.

1. Start the virtual cable:

   ```bash
   make run_cable
   ```

2. Start the receiver:

   ```bash
   ./bin/main /tmp/ttyS11 9600 rx penguin-received.gif
   ```

3. Start the transmitter:

   ```bash
   ./bin/main /tmp/ttyS10 9600 tx penguin.gif
   ```

General usage:

```
./bin/main <serial port> <baud rate> <tx|rx> <file>
```

Supported baud rates: 1200, 1800, 2400, 4800, 9600, 19200, 38400, 57600 and 115200.

### Verify the transfer

```bash
diff -s penguin.gif penguin-received.gif
```

To test error recovery, disconnect the cable or add noise from the virtual cable console during a transfer, then compare the files again.

## Authors

- Jorge Cunha
- Pedro Marques

The base code (`main.c`, `serial_port.c`, header files, virtual cable and Makefile) was provided by the RCOM teaching staff.