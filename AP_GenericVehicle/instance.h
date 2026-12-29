#pragma once

/*
  Declares the vehicle object, "genericvehicle".

  The parameter and scheduler tables hold addresses within this object.
  Its exact type must be known when they are compiled for the tables to
  be constant, and so stay in flash. A program for a subclass of
  AP_GenericVehicle therefore compiles these sources with both of these
  defined; see AP_GenericVehicle/README.md
 */
#ifndef AP_GENERICVEHICLE_CLASS
#define AP_GENERICVEHICLE_CLASS AP_GenericVehicle
#endif

#ifndef AP_GENERICVEHICLE_CLASS_HEADER
#define AP_GENERICVEHICLE_CLASS_HEADER "AP_GenericVehicle.h"
#endif

#include AP_GENERICVEHICLE_CLASS_HEADER

extern AP_GENERICVEHICLE_CLASS genericvehicle;
