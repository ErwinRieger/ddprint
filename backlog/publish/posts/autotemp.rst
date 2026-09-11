
This is what the *autotemp* feature of #ddprint is doing (www.hackaday.io/project/170695-ddprint, www.ibrieger.de/ddprint-3d-printer-firmware.html).

To put it simply:

While parsing/pathplanning the gcode input, the needed volumetric flowrate is computed. Then the required (minimum) temperature for this flowrate is determined using a (automatically measured) material profile of the used filament.

So when printing, the temperature of the hotend is dynamically changed in respect to the currently requested flowrate. This is done in a
feed-forward manner because there is a delay between controlling the hotend heater and the change of temperature in the melting zone/nozzle, of course.

