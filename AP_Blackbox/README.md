# AP_Blackbox

Firmware for an autopilot used only as a data logger, for example in an
aerobatic aircraft flown with other equipment. It is a subclass of
`AP_GenericVehicle`, so it has no servo outputs, RC input or flight logic.

Logging starts when the 3D GPS speed passes `BBOX_SPD`, and the `BBX1` and
`BBX2` messages are logged at 25 Hz. It stops after 20 seconds below that speed.

To build it for a board:

```bash
./waf configure --board BOARD --extra-hwdef=libraries/AP_HAL_ChibiOS/hwdef/include/genericvehicle.inc
./waf blackbox
```

and for simulation:

```bash
./waf configure --board sitl_genericvehicle
./waf blackbox
```
