
Calibrate esteps
=================

How to determine the *e-steps* value for the machine profile.

We will auto-calibrate the e-steps value by extruding some filament and
measuring the moved distance with the flowrate sensor.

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

Calibrate E-Steps
+++++++++++++++++++++++++++

Extrude some filament and measure distance:

::

   ddprint calibrateesteps

Feeder used is a "Fysetc drual drive extuder", it seems there is a 0.9° stepper
installed, therefore the high e-steps value...

Set E-Steps in machine profile
++++++++++++++++++++++++++++++++

Add some safety value to the measured esteps, let's say 2.5%:

::

   echo $((xxx * 1.025))

Edit machine profile and enter new e-steps value:

::

   $EDITOR ~/ddprint-profiles/machine-profiles/UM2-2.json

Done
+++++++++++

::

   cs "Done, Bye :-)"





