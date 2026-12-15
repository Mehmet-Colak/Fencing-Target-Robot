This is the code for my fencing Target Robot. Can be controlled with a regular 21 button IR Remote.

Button | What it does
POWER |	Test mode: all 6 areas light and are read, whatever the toggle says. The clocks show 1111 / 2222 / 3333 and the readings stream to the Serial Plotter. Touch = quiet beep + dim green LED, press = loud beep + bright green LED. Press again to exit.
1 |	Lights the red side for one hit
2 |	Lights the yellow back for one hit
3 |	Lights the white neck for one hit
4 |	Lights the green chest area for one hit
5 |	Lights the blue chest area for one hit
6 |	Lights the purple chest area for one hit
− |	EASY: 15 targets, shows your average reaction time
+ |	HARD: 30 targets, shows your average reaction time
EQ | HARDEST: 30 targets, each lit only for the lit time, shows hits / 30
SHUFFLE | SURVIVAL: endless. Targets start at the lit time and get 0.1 s shorter every 30 hits; one miss ends it.
U/SD | Turns the side + back areas on or off for the games. Starts off at power-up.
|<< | Setting: shortest wait between targets ("Lo")
>>| |	Setting: longest wait between targets ("Hi")
>|| |	Setting: lit time for HARDEST and SURVIVAL's starting time ("On")
MUTE |	Factory reset: settings go back to 1000 / 5000 / 3000 ms
