# ROS 2 Driver for Generic Joysticks and Game Controllers

The joy package contains joy_node, and game_controller node which interface generic joysticks and game controllers to ROS 2. These nodes publish "sensor_msgs/msg/Joy" messages, which contain the state of the devices button and axes. Examples of game controllers are ones that come with recently released game consoles and their after market clones.

The game_controller_node uses SDL2's built device mapping database to give buttons and axes a consistent order in the "sensor_msgs/msg/Joy". Custom mappings can also be supplied using SDL's SDL_GAMECONTROLLERCONFIG environment variable.  A third party tool can be used to create the mapping string. The joy_node supports both joysticks and game controllers but the order that buttons and axes appear with the message will dependend on the manufacturer of the device.

For game_controller_node the following tables detail the indexes of buttons and axes.

| Index | Button |
| -  | - |
| 0  | A (CROSS) |
| 1  | B (CIRCLE) |
| 2  | X (SQUARE) |
| 3  | Y (TRIANGLE) |
| 4  | BACK (SELECT) |
| 5  | GUIDE (Middle/Manufacturer Button) |
| 6  | START |
| 7  | LEFTSTICK |
| 8  | RIGHTSTICK |
| 9  | LEFTSHOULDER |
| 10 | RIGHTSHOULDER |
| 11 | DPAD_UP |
| 12 | DPAD_DOWN |
| 13 | DPAD_LEFT |
| 14 | DPAD_RIGHT |
| 15 | MISC1 (Depends on the controller manufacturer, but is usually at a similar location on the controller as back/start) |
| 16 | PADDLE1 (Upper left, facing the back of the controller if present) |
| 17 | PADDLE2 (Upper right, facing the back of the controller if present) |
| 18 | PADDLE3 (Lower left, facing the back of the controller if present) |
| 19 | PADDLE4 (Lower right, facing the back of the controller if present) |
| 20 | TOUCHPAD (If present. Button status only) |

| Index | Axis |
| - | - |
| 0 | LEFTX |
| 1 | LEFTY |
| 2 | RIGHTX |
| 3 | RIGHTY |
| 4 | TRIGGERLEFT |
| 5 | TRIGGERRIGHT |

For joy_node run `ros2 run joy joy_node` in one terminal and `ros2 topic echo /joy` in another. Pressing buttons and moving sticks can be used to determine at which location they appear in "sensor_msgs/msg/Joy".

## Supported Hardware

This nodes should work with any joystick or game controller that is supported by SDL.

## Published Topics

* joy ([sensor_msgs/msg/Joy](http://docs.ros.org/api/sensor_msgs/html/msg/Joy.html)): outputs the joystick state.

## Subscribed Topics
* joy/set_feedback ([sensor_msgs/msg/JoyFeedback](http://docs.ros.org/api/sensor_msgs/html/msg/JoyFeedback.html): Controls the "rumble" device of a joystick, if it has one.

## Parameters

* device_id (int, default: 0)
  * The joystick device to use. `ros2 run joy joy_enumerate_devices` wil list the attached devices.

* device_name (string, default: "")
  * The joystick name to use.  This can be useful when multiple different joysticks are attached.  If both device_name and device_id are specified, device_name takes precedence.

* deadzone (double, default: 0.05)
  * Amount by which the joystick has to move before it is considered to be off-center. This parameter is specified relative to an axis normalized between -1 and 1. Thus, 0.1 means that the joystick has to move 10% of the way to the edge of an axis's range before that axis will output a non-zero value.

* autorepeat_rate (double, default: 20.0)
  * Rate in Hz at which a joystick that has a non-changing state will resend the previously sent message.  If set to 0.0, autorepeat will be disabled, meaning joy messages will only be published when the joystick changes.  Cannot be larger than 1000.0.

* sticky_buttons (bool, default: false)
  * Whether buttons are "sticky".  If this is false (the default), then a button press will result in a 1 being output, and a button release will result in a 0 being output.  If this is true, then a button press will toggle the current state of the button, and a button release will do nothing.  Thus, hitting the button while it is currently 0 will switch it to 1, and keep it at 1 until the button is pressed again.

* coalesce_interval_ms (int, default: 1)
  * The number of milliseconds to wait after an axis event before publishing a message.  Since the kernel sends an event for every change, this can significantly reduce the number of messages published.  Setting it to 0 disables this behavior.  The default of 1 ms is a good compromise between message delays and number of messages published.

## Technical note about interfacing with joysticks and game controllers on Linux

On Linux there are two different ways to interface with a joystick.  The distinction only makes a difference when attempting to pass through the device into a container or virtual machine.  The first interface is via the joystick driver subsystem, which generally shows up as a device in /dev/input/js0 (or other numbers at the end).  This is the way that the "joy_linux" package accesses the joystick.  The second way to interface is through the generic event subsystem, which generally shows up as /dev/input/event7 (or other numbers at the end).  This is the way that SDL (and hence this "joy" package) accesses the joysticks.

## Supported Hardware

This node should work with any joystick that is supported by Linux.

## API Stability

The ROS API of this node should be considered stable.

[Official Documentation](http://www.ros.org/doc/api/joy/html/)

## Nodes

### joy_node

Provides a generic Linux joystick node.

#### Subscribed Topics

- `joy/set_feedback`
  ([sensor_msgs/msg/JoyFeedbackArray](https://docs.ros.org/en/rolling/p/sensor_msgs/msg/JoyFeedbackArray.html)):
  Force feedback control.

#### Published Topics

- `joy`
  ([sensor_msgs/msg/Joy](https://docs.ros.org/en/rolling/p/sensor_msgs/msg/Joy.html)):
  Outputs the joystick state.

#### Parameters

- `~dev` (`str`, default: `"/dev/input/js0"`): Linux joystick device
  from which to read joystick events.
- `~deadzone` (`double`, default: `0.05`): Amount by which the joystick
  has to move before it is considered to be off-center. This parameter
  is specified relative to an axis normalized between -1 and 1. Thus,
  0.1 means that the joystick has to move 10% of the way to the edge of
  an axis's range before that axis will output a non-zero value. Linux
  does its own deadzone processing, so in many cases this value can be
  set to zero.
- `~autorepeat_rate` (`double`, default: `0.0 (disabled)`): Rate in Hz
  at which a joystick that has a non-changing state will resend the
  previously sent message.
- `~coalesce_interval` (`double`, default: `0.001`): Axis events that
  are received within coalesce_interval (seconds) of each other are sent
  out in a single ROS message. Since the kernel sends each axis motion
  as a separate event, coalescing greatly reduces the rate at which
  messages are sent. This option can also be used to limit the rate of
  outgoing messages. Button events are always sent out immediately to
  avoid missing button presses.
- `~default_trig_val` (`bool`, default: `false`): When this parameter is
  *false*, each button and axis will report a value of 0 until it gets
  pressed/touched. This might be a problem e.g. for the trigger axes
  which should report 1.0 in their default untouched position. Setting
  this parameter to *true* forces the driver to read the actual joystick
  button values on startup and report the correct values even before the
  buttons/axes were touched. There is a small probability that reading
  out the initial state will not work for some combinations of gamepads
  and kernel versions, and that is why this parameter is *false* by
  default.
- `~dev_ff` (`str`, default: "/dev/input/event0" (: autodetection is
  tried if this parameter is not specified)): The device to use for
  accessing force feedback function. It is usually one of
  `/dev/input/event\*` devices. You can use `udevadm monitor`
  command when plugging in the gamepad to tell the right event file
  name.

## Using this Package

For an example of using **joy_node** to control a teleoperation node
with a joystick, see the [tutorials](#tutorials).

In some cases, multiple joysticks may control a single robot. For
example, a user may use the default joystick to drive a robot, but a
second user may wish to use a different kind. Since the button mappings
on each joystick may be different, it will be necessary to remap buttons
on one joystick so they can match. See the
[Joystick Remapper](joystick_remapper) package for details.



```wiki
If you need to use the trigger axes (LT, RT), consider setting ''~default_trig_val'' to ''true''. If this parameter is not set, the triggers report a value of ''0.0'' until they are touched, which is wrong (because the value should be ''1.0'').
```



### Force feedback

Most gamepads offer a force feedback function that can vibrate the
gamepad. For it to work correctly, you have to specify correctly the
`dev_ff` parameter (on Noetic, when this parameter is empty, an
autodetection algorithm tries to guess it).

Once the force feedback device is correctly set, you can control the
force feedback using the `joy/set_feedback` topic. Before trying it
out, make sure the jumping gamepad on your table will not destroy
anything. An example usage can look like this:



```
rostopic pub -1 /joy/set_feedback sensor_msgs/JoyFeedbackArray "array: [ {type: 1, id: 0, intensity: 1.0} ]"
```



The `intensity` field specifies the strength of the vibrations. 0 is
no vibration, 1 is maximum.

#### Finding the correct force feedback device

If you do not know the correct value of the `dev_ff` parameter, here
are a few tips to figure it out.



```wiki
The name of the file you pass to `~dev_ff` parameter can change between reconnects of the gamepad or reboots of your computer. To get a reliable experience, a udev rule giving an explicit name to this device seems like to best solution. Treat the tips in this section just as something you want to use in the initial development phase when you are testing and developing a feature.
```



One way is to look into folder `/dev/input/by-id`.



```
ls -la /dev/input/by-id/
```



The output can look like this:



```
lrwxrwxrwx 1 root root  10 Aug 12 19:08 usb-Chicony_Electronics_Co._Ltd._Integrated_Camera_0001-event-if00 -> ../event14
...
lrwxrwxrwx 1 root root  10 Aug 19 16:02 usb-Microsoft_Controller_3039373132373036323336303438-event-joystick -> ../event18
lrwxrwxrwx 1 root root   6 Aug 19 16:02 usb-Microsoft_Controller_3039373132373036323336303438-joystick -> ../js0
```



The listing shows a few symbolic links, one of them pointing to your
`js0` device. The symlink will end with `-joystick`. Look for a
similarly named file, just ending with `-event-joystick`. You can
either directly pass this value to `dev_ff` (in this case
`/dev/input/by-id/usb-Microsoft_Controller_3039373132373036323336303438-event-joystick`),
or you can follow the symbolic link to one of the `/dev/input/event\*`
files and set the event file as the parameter value (which would be
`/dev/input/event18` in this example).

Some gamepads will not appear in the `/dev/input/by-id` listing - e.g.
Xbox ONE gamepad connected via the wireless dongle and `xow` driver.

In this case, the easiest way to find the force feedback event device is
to disconnect the gamepad (or dongle) and run



```
udevadm monitor
```



Here is an example output of this command after plugging the gamepad
back:



```
KERNEL[181478.230525] add      /devices/pci0000:00/0000:00:08.1/0000:06:00.4/usb6/6-2 (usb)
...
KERNEL[181481.500440] add      /devices/virtual/input/input24 (input)
KERNEL[181481.500573] add      /devices/virtual/input/input24/event18 (input)
KERNEL[181481.500659] add      /devices/virtual/input/input24/js0 (input)
UDEV  [181481.502263] add      /devices/virtual/input/input24 (input)
UDEV  [181481.512791] add      /devices/virtual/input/input24/js0 (input)
UDEV  [181481.551194] add      /devices/virtual/input/input24/event18 (input)
```



You can see that I have connected a gamepad that appeared as
`/dev/input/js0` with the force feedback device being
`/dev/input/event18`.

## Application

### Microsoft Xbox 360 Wireless Controller for Windows

Table of index number of `/joy.buttons`:

  -- ------- -- -------------------------------------- --
     Index      Button name on the actual controller   
     0          A                                      
     1          B                                      
     2          X                                      
     3          Y                                      
     4          LB                                     
     5          RB                                     
     7          start                                  
     8          power                                  
     10         cross key up                           
     11         cross key down                         
     12         cross key left                         
     13         cross key right                        
     14         back                                   
  -- ------- -- -------------------------------------- --

### Microsoft Xbox 360 Wireless Controller for Linux

Table of index number of `/joy.buttons`:

  -- ------- -- -------------------------------------- --
     Index      Button name on the actual controller   
     0          A                                      
     1          B                                      
     2          X                                      
     3          Y                                      
     4          LB                                     
     5          RB                                     
     6          back                                   
     7          start                                  
     8          power                                  
     9          Button stick left                      
     10         Button stick right                     
  -- ------- -- -------------------------------------- --

Table of index number of `/joy.axes`:

  -- ------- -- ------------------------------------ --
     Index      Axis name on the actual controller   
     0          Left/Right Axis stick left           
     1          Up/Down Axis stick left              
     2          Left/Right Axis stick right          
     3          Up/Down Axis stick right             
     4          RT                                   
     5          LT                                   
     6          cross key left/right                 
     7          cross key up/down                    
  -- ------- -- ------------------------------------ --

### Microsoft Xbox 360 Wired Controller for Linux

Table of index number of `/joy.buttons`:

  -- ------- -- -------------------------------------- --
     Index      Button name on the actual controller   
     0          A                                      
     1          B                                      
     2          X                                      
     3          Y                                      
     4          LB                                     
     5          RB                                     
     6          back                                   
     7          start                                  
     8          power                                  
     9          Button stick left                      
     10         Button stick right                     
  -- ------- -- -------------------------------------- --

Table of index number of `/joy.axes`:

  -- ------- -- ------------------------------------ --
     Index      Axis name on the actual controller   
     0          Left/Right Axis stick left           
     1          Up/Down Axis stick left              
     2          LT                                   
     3          Left/Right Axis stick right          
     4          Up/Down Axis stick right             
     5          RT                                   
     6          cross key left/right                 
     7          cross key up/down                    
  -- ------- -- ------------------------------------ --

### Logitech Wireless Gamepad F710 (DirectInput Mode)

Table of index number of `/joy.buttons`:

  -- ------- -- -------------------------------------- --
     Index      Button name on the actual controller   
     0          X                                      
     1          A                                      
     2          B                                      
     3          Y                                      
     4          LB                                     
     5          RB                                     
     6          LT                                     
     7          RT                                     
     8          back                                   
     9          start                                  
     10         Button stick left                      
     11         Button stick right                     
  -- ------- -- -------------------------------------- --

Table of index number of `/joy.axes`:

  -- --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- -- ------------------------------------------------------------------------------------------------------------ --
     <tablestyle="margin:0.5em 0px 0px 0.5em;border-collapse:collapse;border:1px dotted rgb(211, 211, 211);"style="padding:0.25em 0.5em;border:1px dotted rgb(211, 211, 211);">Index      <style="padding:0.25em 0.5em;border:1px dotted rgb(211, 211, 211);">Axis name on the actual controller   
     <style="padding:0.25em 0.5em;border:1px dotted rgb(211, 211, 211);">0                                                                                                                  <style="padding:0.25em 0.5em;border:1px dotted rgb(211, 211, 211);">Left/Right Axis stick left           
     <style="padding:0.25em 0.5em;border:1px dotted rgb(211, 211, 211);">1                                                                                                                  <style="padding:0.25em 0.5em;border:1px dotted rgb(211, 211, 211);">Up/Down Axis stick left              
     <style="padding:0.25em 0.5em;border:1px dotted rgb(211, 211, 211);">2                                                                                                                  <style="padding:0.25em 0.5em;border:1px dotted rgb(211, 211, 211);">Left/Right Axis stick right          
     <style="padding:0.25em 0.5em;border:1px dotted rgb(211, 211, 211);">3                                                                                                                  <style="padding:0.25em 0.5em;border:1px dotted rgb(211, 211, 211);">Up/Down Axis stick right             
     <style="padding:0.25em 0.5em;border:1px dotted rgb(211, 211, 211);">4                                                                                                                  <style="padding:0.25em 0.5em;border:1px dotted rgb(211, 211, 211);">cross key left/right                 
     <style="padding:0.25em 0.5em;border:1px dotted rgb(211, 211, 211);">5                                                                                                                  <style="padding:0.25em 0.5em;border:1px dotted rgb(211, 211, 211);">cross key up/down                    
  -- --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- -- ------------------------------------------------------------------------------------------------------------ --

## Tutorials

Tutorials for other devices can be found in
[Tutorials](https://index.ros.org/p/joystick_drivers).

## Troubleshooting

### Errors when using joy

#### Error: Couldn't open joystick



```
user@prX:rosrun joy joy_node
[ INFO] 1254256422.863852000: Started node [/joy_node], pid [24689], bound on [nsf], xmlrpc port [56918], tcpros port [33023], logging to [/u/watts/ros/rc/log/joy_node_24689.log], using [real] time
[ERROR] 1254256422.883483000: Couldn't open joystick /dev/input/js0. Will retry every second.
```



**Solution:**

- Is the joystick connected? The joystick won't work if it's not
  plugged in. Connect the joystick and retry.

<!-- -->

- Machine set correctly This can also mean you're running joy_node on
  the wrong machine. Make sure you're running the node on the right
  machine. Check to make sure that the port is open.
  

```
ls -l /dev/input/js0
```

 You may have to add permissions:
  

```
chmod +rw /dev/input/js0
```

 If you're sure you're connected, try using
  jstest to view the joystick. 

```
sudo jstest /dev/input/js0
```



<!-- -->

- PS3 joystick not connected. If you're using a PS3 joystick, you will
  have to pair it properly, and connect it. See:
  [Pairing a PS3 joystick](https://index.ros.org/p/ps3joy).

#### Error: Joystick control is inaccurate / moves robot when deadman switch is pressed

(This one assumes you are encountering the error while using
teleop_joystick.launch) Use ` rostopic echo joy ` to see the joystick
commands being sent out. When the joysticks are at rest (centered) all
of the axes should be 0. If they are not, then the joystick itself is
malfunctioning. Try removing its batteries and putting them back in.

It may also be necessary to re-mate the joystick to the wireless
receiver in order to re-zero the joystick axes.
