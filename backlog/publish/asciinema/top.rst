
The top command
===============

The *ddprint top* command is used to query statistics about the timing
of the tasks running in the firmware.
It is used to profile the firmware and to check if the mass storage
device (sdcard or usb-storage) is fast enough.

Check printer connection
++++++++++++++++++++++++

A ddPrinter (um2) is connected over usb-serial:

::

   ls -l /dev/ttyACM0
   ddprint getprintername

Run ddprint top command
++++++++++++++++++++++++

Execute *ddprint top* command (printer is idle):

::

   ddprint top

Meaning of the data shown
+++++++++++++++++++++++++

The *top* command lists profiling information for the different tasks
running in the firmware (implemented using the great *ProtoThreads* library).

For every task the following columns are displayed:

* Taskname
* Number of calls
* Summary of the runtime in milliseconds
* The longest time that this task used, in milliseconds

IOStats is listing the timing of the IO related tasks, e.g. reading
and writing the mass storage device.

Task state after homing
+++++++++++++++++++++++

The previous example showed the task timings in the idle state of a 
just switched on printer. Now let the printer do some moves and look
at the task state again:

::

   ddprint home
   ddprint top

We can see the increased numbers in the IOStats section. This is because the
step-data for the homing moves is stored to and read from the mass storage device.

Note the runtime of the read and write tasks, they need to be fast to avoid buffer
underruns. In this case they are in the range of 5 milliseconds and this is fast enough.

Task state when printing
++++++++++++++++++++++++

This is an example of the *ddprint top* output after doing a print of about 60 mB of data.

::

   cat /tmp/top-printing.txt

Note the large number of task calls and the many read and write calls. Read/writes were
still fast enough in the range of 6 millisecons.

Done
++++

Thats it for the top command, so far.

::

   cs "Done, Bye :-)"





