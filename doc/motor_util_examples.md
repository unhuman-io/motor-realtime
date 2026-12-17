# Motor util examples
- [Motor util examples](#motor-util-examples)
  - [Help](#help)
  - [Listing devices](#listing-devices)
  - [Selection commands](#selection-commands)
    - [By devname](#by-devname)
    - [By name](#by-name)
    - [By serial number](#by-serial-number)
    - [By path](#by-path)
  - [Reading status](#reading-status)
    - [Commonly used read options](#commonly-used-read-options)
    - [Reading to csv](#reading-to-csv)
  - [Set](#set)
    - [Set subcommands](#set-subcommands)
  - [API](#api)
  - [Performance](#performance)

## Help
```console
$ motor_util -h
```
For a subcommand, e.g. `set`
```console
$ motor_util set -h
```
Note that tab completion (`bash`, `zsh`, `fish`) is available for all the motor_util commands. `motor_util`
itself says what fits, from the options it parses with:
```console
$ motor_util --complete set --mode po        # what tab offers for "motor_util set --mode po"
position
position_tuning
$ motor_util --complete-value eth-interfaces # one list only, for the completion of other programs
enp3s0-
```
`--complete-value` takes an option of `motor_util` (`-e`, `--names`) or `eth-interfaces` or `can-interfaces`.

## Listing devices
```console
$ motor_util
2 connected motors
         Dev      Name  Serial number        Version           Path
-------------------------------------------------------------------
   /dev/mtr1        wl   206033683053       v0.1-210          1-1.1
   /dev/mtr0        J1   208C366B4752       v0.1-219            1-7
```

## Selection commands
By default all motors will be connected when executing a command. Commands can 
be limited to a subset of connected motors by using the below options for 
selecting motors. In addition the order of the the selection affects the order of 
the commands or statuses read, so one can use a motor selection command to ensure 
consistent ordering.
### By devname
```console
$ motor_util -d /dev/mtr0 /dev/mtr1
2 connected motors
...
```

### By name
```console
$ motor_util -n J1 wl
2 connected motors
...
```

### By serial number
```console
$ motor_util -s 208C366B4752 206033683053
2 connected motors
...
```

### By path
Note the path is well defined by the hub structure and the ports. That is a device 
on port 1 of hub 1 that is on port 1 of the host PC will always show up as 1.1. The 
initial 1 is the usb root hub. A system may have several root hubs, each of which 
is capable of 480 Mbps USB.
```console
$ motor_util -p 1-7 1-1.1
2 connected motors
...
```

By default the motor_util command will print the list of the selected motors before 
printing out any other responses. Using the `--no-list` argument will suppress 
that output. The responses to commands below are all shown as if the command was 
run as `motor_util --no-list`, but `--no-list` was not shown below to reduced 
clutter.

With `--no-list`, motors that are given by address (`--can can0:5`, 
`--eth-l2 eth0-MAC`, `--ips IP`) are also not asked for their name, versions and 
serial number when they are opened, which makes the command faster. Their messages 
version is then not checked, and a motor that is not there is only noticed when it 
does not answer. Add `-c` to keep the questions and the check.

## Reading status
By default at a frequency of 1000 Hz
```console
$ motor_util read
...
mcu_timestamp0, host_timestamp_received0, motor_position0, joint_position0, iq0, torque0, motor_encoder0, reserved00, reserved10, reserved20, 
 349382901, 0,  0.00000,  0.00000, -0.53306,  0.00000, 0, 0.00000, 349386072, 349369072, 
 ...
```
The statuses are read by a realtime thread (`MotorThread`) and printed by the rest of 
the program, so a slow terminal or file does not change when the motors are read. If 
the printing falls about 100 statuses behind, the ones it did not get to are left out 
and a message at the end says how many. 
The thread asks for realtime scheduling (SCHED_FIFO) and locks its memory, for which 
`motor_util` needs the capabilities described under [Trajectory](#trajectory). Without 
them it says so and runs with ordinary scheduling. `--cpu` keeps the thread on one cpu, 
see [Performance](#performance) for which. `--scheduler normal` is ordinary scheduling 
by choice, and `--scheduler deadline` is SCHED_DEADLINE, which reads less often than 
asked when the motors take a large part of the period to answer. 
With deadline the thread may run for `--deadline-runtime` of each period, .9 if not 
given. The kernel refuses a part that its cpus have no room for ("Device or resource 
busy"), which happens in a cpuset of one slow cpu: `--deadline-runtime .5` fits there. 
At a `--frequency` that the motors can't answer at, the reads follow each other as 
fast as the answers come. 
With `trajectory`, `read` prints the statuses that the trajectory thread reads: all of 
them, or every few to come near `--frequency`.

### More than one program on a CAN node
A node answers a request for its status with a frame of the same CAN id as the 
request. If two programs ask one node at the same time, a request can go out while 
the node sends an answer: the two frames destroy each other and are sent again, and 
a node that this happens to often enough leaves the bus until it is reset. 
`motor_util` therefore takes turns with other programs, by a lock for each request 
and the wait for its answer (also when it looks for the nodes). That costs a read a 
few us. `--no-can-lock` leaves it out. A program that uses the library gets the lock 
with `MotorCAN::set_lock_requests(true)`, and it only helps between programs that all 
have it, of a version with the same lock.

The lock is a System V semaphore (`ipcs -s` lists them, with keys that start `0x6f`), 
which the programs get in the order they ask:
- Two programs that both read as fast as the node answers (`--frequency` above what 
the bus gives) get every other turn, and three every third.
- The semaphore of a program that ends with it, however it ends, is free again. A 
program that is stopped with it (ctrl-z) keeps it: another that does not get the lock 
within 1 s says so and goes on without it.
- There is no priority. A realtime program waits for the turn of each program that 
asked before it, and for one with ordinary scheduling that a busy computer keeps off 
its cpu while it has the lock.
- Programs in a container share it with those outside only if the container has the 
host's ipc namespace (`docker run --ipc=host`).
- systemd removes the semaphores of a user whose last session ends (`RemoveIPC` in 
`logind.conf`, yes unless set), also while a program of that user runs. A program whose 
semaphore is gone makes it again.

The text api has such a lock too, always, on every kind of connection: a request and 
its answer are one program's at a time.
- CAN and USB: a lock of its own, so a status read does not wait for a text request.
- Ethernet: one lock for a node's text api and its status. Its firmware does not always 
answer a status request that comes together with a text request.
- UDP and UART: one lock for everything that is asked of a motor, which answers one 
request at a time. Programs share a UART motor by it: each reads the port only for its 
own exchange. (One program at a time could open a UART motor before.)

`motor_util --lock` (`MotorManager::lock()`) keeps a motor to one program for commands, 
as long as that program runs: the commands of another are not sent, and it says which 
program has the lock. Reads and the text api stay open to all.

### Commonly used read options
- -s,--timestamp-in-seconds   Report motor timestamp as seconds since start and unwrap
- --frequency FLOAT           Read frequency in Hz
- --text TEXT=[log] ...       Read the text api for variable
- -t,--host-time-seconds      Print host read time
- --csv                       Convenience to set --no-list, --host-time-seconds, and --timestamp-in-seconds

### Reading to csv
Using the `--csv` option above provides a csv readable format that is output to the 
terminal. This can be redirected to a file, or printed and redirected to a file using 
`tee`. A file that is slow to write no longer delays the reads, see above, but a buffer 
like the one of `tee` still helps the printing to keep up.
```console
$ motor_util read --csv > data.csv
$ motor_util read --csv | tee data.csv
$ motor_util read --csv | tee data.csv > /dev/null  # write to file with buffering
```

## Set
The `set` command is used to send commands to the motors. The command will be 
duplicated and sent to any selected motor controllers, which is all connected 
motor controllers by default. Below are a selection of the modes and commands that 
are often used
```console
$ motor_util set --mode open        # phases floating
$ motor_util set --mode damped      # phase shorted
$ motor_util set --mode current --current 1     # 1 A current command
$ motor_util set --mode position --position 10  # 10 rad position command
$ motor_util set --mode velocity --velocity 5   # 5 rad/s velocity command
$ motor_util set --mode torque --torque 3       # 3 Nm torque control command
$ motor_util set --mode reset       # hard motor controller reset
```

### Set subcommands
`set` also has subcommands that are used for sending specific command packets 
to the motor controller. The two common ones are `position_tuning` and `current_tuning`. 
They both work similarly. They are used to generate simple cycling trajectories 
that are useful for tuning control gains and seeing the response. In either current 
or position they can produce a sine wave, a linear frequency chirp sine wave, a 
square wave, or a triangle wave. Some examples are:
```console
$ # position control square wave with parameters below. Bias is the center offset
$ motor_util set position_tuning --amplitude 1 --frequency 2 --bias 3 -- mode square
$ # current control chirp starting from 0 and increasing at 10 Hz/s
$ motor_util set current_tuning --amplitude 1 --frequency 10 --mode chirp
```

## Trajectory
The tuning modes above generate the trajectory in the motor controller. The 
`trajectory` command generates it on the host instead: it sends commands with the 
position and the velocity of the trajectory at a fixed frequency, from a realtime 
thread (`MotorThread`), until ctrl-c or `--duration`. The position is relative to 
where each motor is at the start unless `--absolute` is given, and the last command 
is to stay in place with zero velocity.
The thread asks for realtime scheduling and locks its memory, which a user may only 
do through the capabilities that the package sets on the installed `motor_util` 
(`make setcap` for one in a build directory). Without them it says so and runs with 
ordinary scheduling.
```console
$ # 1 rad, 2 Hz sine wave in position mode, commands at 1000 Hz
$ motor_util trajectory --amplitude 1 --wave-frequency 2 --frequency 1000
$ # log the statuses the thread reads while it runs, for 10 seconds
$ motor_util trajectory --amplitude 1 --duration 10 read --csv > data.csv
$ # noise with a flat spectrum from 1 to 50 Hz that stays within 0.2 rad
$ motor_util trajectory --amplitude .2 --wave random --band 1 50
$ # other modes and command fields come from set, which doesn't send by itself here
$ motor_util set state --kp 10 --kd .1 trajectory --amplitude 1 --wave triangle
```

## API
There is also a separate communication channel over USB that is used for tuning 
and debugging. It is referred to as the "text api" as it communicates using ASCII 
text. `motor_util` can be used in an interactive `--api` mode with responses to 
prompts or it can be used from command line arguments. In `--api` mode, tab 
completion is supported and it can also give the commands supported by typing `help`. 
Some api parameters can be both set and read. To set use `=` without a space as 
shown below. Enter will repeat the last command.
```console
$ motor_util --api
3v3
3.279755
ia
-1.587687
t_exec_fastloop
673
kp=2  
kp set 2
t_exec_mainloop
4480

4541

4479
```
Api parameters can also be set or read one time from the command line as follows:
```console
$ motor_util --set-api kp
wl: 200.000000
$ motor_util --set-api kp=2
wl: kp set 2
```
A request of more than a packet (64 bytes) is sent in several, up to the 
1000 bytes that the firmware takes. Firmware from before this has no answer to it, and 
`motor_util` says so.
Api can also be read using `read --text`. This allows for reading one or more values. 
Also the `log` is a special api variable that stores multiple log messages and is the 
default variable when using `read --text`. Reading the log will continue to follow
and print as new messages are added to the log by the motor controller.
```console
$ motor_util read --text    # read --text log is implied
Motor encoder init failure
Output encoder init failure
drv configure failure
3v3: 3.344064
finished startup
$ motor_util read --text ia ib ic --frequency 10    # frequency is supported in text mode
-0.115585, -0.194335, 0.007279
-0.131699, -0.194335, 0.071733
...
```

Api parameters generally are used for debugging and tuning and the names tend to be short versions of variable names. Some parameters and read only and some are read/write. A non exhaustive list of many useful parameters as of 6/8/22 are:
| Parameter             | Access  | Description                                         |
|---------------------- | ------- | --------------------------------------------------- |
| 3v3                   | r       | Measured 3.3 voltage (V)                            |
| vbus                  | r       | Measured bus voltage (V)                            |
| Tdsp                  | r/w     | Measured microcontroller temperature (C)            |
| kp                    | r/w     | Position control P gain (A/rad)                     |
| kd                    | r/w     | Position control D gain (As/rad)                    |
| ki                    | r/w     | Position control I gain (A/rad/s)                   |
| ki_limit              | r/w     | Position control I term saturation (A)              |
| max                   | r/w     | Position control output current saturation (A)      |
| vlimit                | r/w     | Position control velocity limit (rad/s)             |
| output_filt           | r/w     | Position control output filter (hz)                 |
| velocity_filt         | r/w     | Position control velocity feedback filter (hz)      |
| ikp                   | r/w     | Current control P gain (V/A)                        |
| iki                   | r/w     | Current control I gain (V/A/s)                      |
| iki_limit             | r/w     | Current control I term saturation (V)               |
| imax                  | r/w     | Current control output saturation (V)               |
| idkp                  | r/w     | Current control D axis P gain                       |
| idki                  | r/w     | Current control D axis I gain                       |
| idki_limit            | r/w     | Current control D axis I term saturation            |
| idmax                 | r/w     | Current control D axis output saturation            |
| usb_err               | r       | Counter of number of packet communication errors    |
| index_received        | r       | 1 if a motor index pulse received                   |
| index_offset_measured | r       | Offset between electrical zero and mechanical zero  |

## Performance
`motor_util` is not meant for performance but it can be used to both test performance 
and also may be useful to have fixed frequency measurements. The motor controller 
system is currently not meant to be synchronized with the host PC in any way. 
However, if the host PC sends out USB commands and requests statuses at a fixed 
frequency and is expedient about processing the results, the system may behave 
as a mostly synchronized system. This can be useful if one wants fixed frequency data 
for processing or to check latency in responses. I have found a number of techniques 
to be useful when trying to get the most performance from the host PC running 
`motor_util`. First it helps to prevent the host PC from going into "idle mode". 
An easy way to do this is to install and run `cyclictest`, which will prevent idle 
mode and also do some continuously running latency tests.
```console
$ sudo apt install rt-tests
$ sudo cyclictest
```
Second, running `motor_util` at high priority will allow it to usurp other 
processes and get better latencies.
```console
$ sudo chrt -f 99 motor_util read --read-write-statistics
```
Next pinning to a specific cpu core is also useful in that by default the process 
will move between cores and cause some latency during that process
```console
$ sudo taskset -c 11 chrt -f 99 motor_util read --read-write-statistics
```
The reads and writes are in a thread of `motor_util` that asks for SCHED_FIFO itself, 
see [Reading status](#reading-status), and `--cpu 11` keeps that thread on a cpu as 
`taskset` does the program here. Neither needs `sudo` if `motor_util` has its 
capabilities.

The cpu to choose is the one that handles the interrupt of the interface the motors 
are on. Each read waits for the motors to answer, and the answer arrives as that 
interrupt: a thread on another cpu is then woken on a cpu that has gone idle 
meanwhile, which takes longer and not always the same time. With a motor on a PCI CAN 
interface, 10000 reads per second were asked for: 3000 a second came unpinned, with 
50 us of jitter, and 3300 with 10 to 20 us on the cpu of the interrupt.
```console
$ # the cpu that handles the interrupt of can0 (PCI), or see /proc/interrupts
$ cat /proc/irq/$(cat /sys/class/net/can0/device/irq)/effective_affinity_list
13
$ motor_util --can can0 read --statistics --frequency 10000 --cpu 13
```
It also may make sense to isolate that cpu core or your system so that other processes 
can't run on it unless specifically requested to. This is done the the Linux 
kernel command line that is used at boot. For `systemd-boot` on Pop OS form me this 
is done by editing `/boot/efi/loader/entries/Pop_OS-current.conf` to add `isolcpus`, then
maybe run `sudo bootctl update` and reboot.
```
...
options root=UUID-... ro quiet loglevel=0 systemd.show_status=false splash isolcpus=5,11
```
Above I isolated both cores of one cpu that has hyperthreading.

Next one can also pin the USB interrupt to that same core. This allows return from system calls 
between the `motor_util` process and the system to be on the same cpu.
```console
# cat /proc/interrupts
...
 130:      29356          0      23170      19089          0          0     601535          0          0          0    9228258          0  IR-PCI-MSI 327680-edge      xhci_hcd
# irqbalance --banirq 130
# echo 11 > /proc/irq/130/smp_affinity_list
```
And a final improvement in performance is possible by installing preempt rt linux 
kernel patches.

With all these settings in place one can use the `read --read-write-statistics` 
command to see the various read and write times and the period measurements in ns. 
THe final number in the output is the ~avg_hops~ count and refers to on average 
how many host PC loops behind the `host_timestamp_received` on the motor controller 
is versus the `host_timestamp` sent. The goal is to have this number be 0, meaning that 
for each host PC loop data is read then set and the response read by the next loop 
shows that the data set from the last loop has been received and processed. As frequency 
is increased the average hops will increase from 0 indicating that data is becoming 
pipelined, i.e. several the response in a read may be the response to a set from 
several host PC loops prior. For the best realtime control it's recommended to work 
at the max frequency that "avg_hops" is at or near 0. On my laptop with the modifications 
above this is about 3 kHz
```console
sudo taskset -c 11 chrt -f 99 motor_util read --read-write-statistics --frequency 3000
```
