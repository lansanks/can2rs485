# RS485-CAN Motor Bridge Task Context

## Task Background

This project builds a protocol conversion module for a motor chain.

The existing system uses RS485-controlled motors connected in series. A new CAN-controlled motor needs to be inserted at the end of the motor chain. Because the upstream controller speaks RS485 while the new motor speaks CAN, this project uses a dedicated conversion module to translate RS485 motor messages to CAN motor messages, and eventually translate CAN feedback back to the RS485 side if required by the original control flow.

The conversion module has already been designed. It uses an STM32 MCU as the logic processor for the RS485-to-CAN bridge.

## Repository Context

The current repository is the STM32Cube project for the conversion module.

Important files and directories:

- `stm32_project.ioc`: CubeMX configuration file.
- `Core/`: CubeMX-generated application source.
- `Drivers/`: STM32 HAL/CMSIS drivers.
- `inf/`: hardware and protocol reference documents.

The `inf/` directory contains:

- Conversion module schematic images.
- RS485 motor manual, including RS485 protocol details.
- CAN motor manual, including CAN protocol details.

## Hardware Intent

The board bridges two physical buses:

- RS485 side: receives and eventually responds to messages compatible with the existing RS485 motor chain.
- CAN side: sends commands to and reads feedback from the added CAN-controlled motor.

The expected final role of the STM32 module is:

1. Listen to RS485 motor-control messages from the existing chain.
2. Parse the relevant RS485 command frame for the virtual or added motor.
3. Convert the command fields into CAN motor command frames.
4. Send CAN commands to the CAN motor.
5. Read CAN motor feedback.
6. Convert feedback into the format expected by the RS485 controller if needed.

## Current Code Status

CubeMX has already been used to generate the initial STM32 code framework.

The project should be treated as an embedded STM32 HAL project. Before changing code, inspect the generated peripheral configuration and keep edits inside user-code-safe regions where practical.

## Planned Validation Route

The intended development and validation sequence is:

1. **RS485 loopback test**
   - Write a simple RS485 loopback or receive test.
   - Confirm that the STM32 can correctly receive RS485 messages.
   - Validate baud rate, direction control, wiring, and basic UART/RS485 behavior.

2. **CAN loopback test**
   - Write a CAN loopback test.
   - Confirm that the STM32 FDCAN peripheral can transmit and receive CAN frames correctly.
   - Validate CAN configuration before connecting the real motor.

3. **Standalone CAN motor control**
   - Connect the CAN-controlled motor.
   - Port or adapt the CAN motor STM32 driver/library.
   - Verify that the STM32 can independently communicate with and control the CAN motor.
   - Start with safe commands such as query/status, enable/disable, zero torque, or very low speed/current commands.

4. **RS485 parsing side**
   - Connect the RS485 side.
   - First read and parse incoming RS485 data only.
   - Confirm that valid motor command frames can be recognized and decoded.
   - Verify IDs, frame headers, payload fields, checksum/CRC, and timing.

5. **Bridge integration**
   - Map decoded RS485 command fields to CAN motor command fields.
   - Send CAN commands based on received RS485 frames.
   - Read CAN feedback.
   - If the RS485 controller expects a response, synthesize and send the corresponding RS485 feedback frame.

6. **Controlled end-to-end test**
   - Start with low-risk control values.
   - Confirm that the CAN motor moves as expected.
   - Add timeout handling, fault handling, command limiting, and safe stop behavior.

## Important Engineering Notes

- Do not assume that byte-level communication success means protocol-level success. Validate full frame parsing and checksum/CRC behavior.
- For CAN validation, internal loopback is useful but does not prove that the external CAN transceiver, wiring, termination, and motor-side protocol are correct.
- The CAN motor should be tested independently before bridging it into the RS485 chain.
- The RS485 bridge should first run in read-only/listen-only mode to avoid disrupting the existing motor bus.
- Final control should include safety limits, timeout behavior, and a reliable stop/disable path.

## Suggested First Step For A New Codex Session

Read this file, then inspect:

1. `inf/` for the schematic and motor manuals.
2. `stm32_project.ioc` for CubeMX peripheral configuration.
3. `Core/Src/main.c`, `Core/Src/usart.c`, and `Core/Src/fdcan.c` for the generated STM32 HAL code.

Then proceed with the next validation step requested by the user.
