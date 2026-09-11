
Calibrate flowrate sensor (FRS)
===============================

How to determine the *filSensorCalibration* value for the machine profile.

We will auto-calibrate this value by extruding some filament at different
speed and measuring the ratio of extruder stepper steps and flowrate sensor counts.
Then the averate ratio of all measurements is built.

Situation is: PLA filament is loaded, *bowden tube is disconnected* from
feeder/flowratesensor (FRS).

Check printer connection
+++++++++++++++++++++++++++

A ddprinter (um2) is connected over usb-serial:

::

   cd ddprint
   scripts/ddprint.env
   ls -l /dev/ttyACM0
   ddprint getprintername

Calibrate FRS
+++++++++++++++++++++++++++

Extrude some filament and measure ratio of (stepper steps)/(sensor counts):

::

   ddprint calibratefilsensor

Set FRS calibration value in machine profile
+++++++++++++++++++++++++++++++++++++++++++++

Edit machine profile and enter new calibration value:

::

   $EDITOR ~/ddprint-profiles/machine-profiles/UM2-2.json

Done
+++++++++++

::

   cs "Done, Bye :-)"





