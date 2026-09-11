
The getstatus command
=====================

The *ddprint getstatus* command is used to query the current state of the printer.

A short form of this commmand is the *ddprint stat* command.

Check printer connection
++++++++++++++++++++++++

A ddPrinter (um2) is connected over usb-serial:

::

   ls -l /dev/ttyACM0
   ddprint getprintername

Query printer state
+++++++++++++++++++

Call getstatus (printer is idle):

::

   ddprint getstatus
   # Or use the short form:
   ddprint stat

Meaning of fields
+++++++++++++++++

The printer state consists of some commonly known fields and some unique ddPrint
specific information.

Commonly known infomation are things like
------------------------------------------

* Printer state (idle, printing).
* Temperature of hotend (T1, in brackets shown is the target temperature and the current 
  PWM value of the hotend heater) and bed temperature (target temperature in brackets).
* The amount of data downloaded to the mass storage of the printer (swapsize) and the amount
  of data left to print (swap).

ddPrint specific information are
--------------------------------

* The current *grip value* of the feeder (grip) measuerd by the flowrate sensor, a value
  of 1.0 means "no slippage".
* The current *slowdown value*, if the feeder is slipping or if the hotend temperature is 
  to low, the printspeed is lowered to allow the hotend to catch up. A zero slowdown value
  means no slowdown, e.g. printspeed is the speed specified in the input gcode.
* *Templow* counter: the number of printmoves (e.g. G1 gcodes) where the temperature
  of the hotend was to low for the requested flowrate and the printspeed was lowered.
* *Griplow* counter: the number of printmoves (e.g. G1 gcodes) where there was feeder 
  slippage, e.g. the extrusion system could not deliver the requested flowrate. Printspeed
  was lowered appropriate for this moves.

Misc information shown
----------------------

Some misc information about internal buffer usage is shown, too. This is for development and
debugging reasons.

Printer state when printing
+++++++++++++++++++++++++++

How getstatus looks like when printing with the *ddprint print* command.

Two realworld examples of the printer state when printing, note the following:

* State is *printing*, of course, and hotend/bed are hot.
* ddPrint host software has parsed and downloaded about 21 mB of data (swapsize)
  and about 18 mB data is left to print (swap). The download of printing-data continues
  while printing, in this example the amount of data to print was in the range of 60 mB.
* Grip is 97% in the first example (and no slowdown) and 82% in the second case with
  a slowdown value of 12%.
* The temperature limiter slowed down 74 moves (templow field) and 1017 respective 
  1019 moves were slowed down because of feeder slippage (griplow field). The input
  file in this case consisted of 425776 lines of gcode.

Done
+++++++++++

Thats it for the getstatus command, so far.

::

   cs "Done, Bye :-)"





