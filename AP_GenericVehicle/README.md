# AP_GenericVehicle

A vehicle with sensors, state estimation, logging and MAVLink, but no flight
logic, RC input or servo outputs.

It can be used as it is, or as the base class for something more specialised.
`AP_Blackbox` is an example. A subclass has its own directory, with:

- a class derived from `AP_GenericVehicle`. It may override `init_ardupilot()`,
  `ahrs_update()` (called at the main loop rate), `update_logging_25Hz()` and
  `update_logging_50Hz()`, and should call the base class method in each.
- its parameters, if any, in an `AP_Param::GroupInfo` table. Set
  `subclass_params` and `subclass_var_info` in the constructor.
- `main.cpp` and `version.h`, based on the ones here.
- a `wscript` which also compiles the sources here, other than `main.cpp`, with
  `AP_GENERICVEHICLE_CLASS` and `AP_GENERICVEHICLE_CLASS_HEADER` defined.
