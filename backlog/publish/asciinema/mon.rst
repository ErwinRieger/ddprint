
The mon command
===============

The *ddprint mon* command is a combination of the *ddprint getstatus* and the
*ddprint top* command. They are called periodically until the *ddprint mon* command
is terminated (using Control-C).

The printer position (in steps) and the free memory is shown, too.

This can be used to watch the cooldown of the printer or to watch a detached
print process, for example.

Check printer connection
++++++++++++++++++++++++

A ddPrinter (um2) is connected over usb-serial:

::

   ls -l /dev/ttyACM0
   ddprint getprintername

Run the ddprint mon command
+++++++++++++++++++++++++++

Execute *ddprint mon* command:

::

   ddprint mon

Meaning of the data shown
+++++++++++++++++++++++++

For the meaning of the shown information see the *ddprint getstatus* and the
*ddprint top* command.

Stop ddprint mon command
++++++++++++++++++++++++

Press Control-C to stop the *ddprint mon* command.

Done
++++

Thats it for the mon command, so far.

::

   cs "Done, Bye :-)"





