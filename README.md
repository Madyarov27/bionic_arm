My project is a bionic arm designed for disabled people, and hobbyists alike looking to hop into a very cool project. The arm is entirely 3d printed. To build it, you need to buy all the electronic parts listed in this README.md, use the gerber file in the repository to order a PCBA from JLCPCB, print all parts listed in repository's /parts folder, and assemble the arm, which will take 3-4 hours in preferable conditions. To use it, install the code listed in the .ino file, wire all electronics correctly, and boot it up. 

I started this project because it is an uncommon combination of technical complexity, genuine usefulness to people in need, and feasibility in execution for someone diligent and stubborn. It is a way better hobbyist milestone than say, an RC car, a drone, or a hexapod. 

Components:
1. Electronics
  ~330–400 grams of 3d printer filament. Preferably PETG if someone is going to seriously use the arm, and a larger printer like Bambu Lab P1S so plate fits every part comfortably.
  AD8232 ECG sensor + gel electrode pads. 
  XL4015 buck converter. 
  2S LiPo battery + its charger
  XT60 connector + power switch. 
  Jumper wires
  LED, buttons x3, and RGB LED
2. Actuators
   5x MG995 servos
   1x MG90 or SG90 servo
3. Mechanical
   Tendons: thin steel wire or dental floss
   Elastic cord
   ~20 M3 screws 
   ~10 M2 self-tapping screws
   Zip ties
   Superglue




The PCBA is based on the following: 
ESP32-S3 module (WROOM): the microcontroller that runs the firmware
USB-C port: programming and serial monitor
AMS1117 regulator: turns voltage into 3.3V for the ESP32 and sensor. 
J2 screw terminal: battery input
J18 screw terminal: servo power 
1000 uF capacitors: smooth the servo power when servos jump. 
6 servo headers 
Status LED on GPIO18
RGB LED header (J11) on GPIO41
Muscle sensor header 
FSR header 


Something that I think is important to state is that the CAD will probably change slightly after submission. I will add new shafts for wires so its not chaotic and doesnt interfere with tendons, and might also add servo for wrist movement. I will of course update the github repo data to provide up-to-date information about my project. Also, I will likely will not have the myoware muscle sensor 2.0 with me by the time it's the event in Shenzhen, so I will have to use CJMCU-8232 as a substitute, which works fine but not ideal for long term use. Another thing is that I used AI for quick firmware code. I will fix it very soon. 
