### Introduction

The Koala2.5 board is an extension board that enhances the capabilities of the Koala robot. It provides additional features and functionality to the base robot. This user manual aims to guide users in understanding and utilizing the Koala2.5 board effectively.

### Prerequisites

To use the Koala2.5 board, ensure that you have the following:

- Koala robot with the Koala2.5 extension board
- Koala library

### Try it without keys / hardware

No robot is needed: `tools/koala_sim.py` is a virtual Koala 2.5 controller on a
pseudo-terminal that answers the library's ASCII commands with synthetic sensor
data. On Linux (or WSL; the library needs `termio.h`, so it does not build on
Windows directly) with `gcc`, `make` and `python3`:

```sh
make demo
```

This builds `libkoala` and the examples, starts the simulator and runs
`examples/koala_test` against it: it types `ms 100 100`, `u` (ultrasonic
distances from the simulator), `s` (stop) and `q`, and ends with
`OK: koala_test talked to the virtual Koala ...`. To type the menu commands
yourself, run `make demo-interactive`. To point any program at the simulator
by hand:

```sh
python3 tools/koala_sim.py        # prints the pty path, e.g. /dev/pts/3
KOALA_PORT=/dev/pts/3 LD_LIBRARY_PATH=build-x86/lib ./examples/koala_test
```

On the robot nothing changes: without `KOALA_PORT` (or `--port <device>`) the
library opens `/dev/ttyS1` as before.

### Usage

To start using the Koala2.5 board, follow these steps:

1. Include the necessary headers in your code:

```c
#include <koala/koala.h>
```

2. Initialize the Koala library:

```c
if ((koala_init(argc, argv)) < 0) {
    fprintf(stderr, "ERROR: Unable to initialize the Koala library!\n");
    return -1;
}
```

3. Use the provided functions to interact with the Koala2.5 board. For example, you can retrieve the firmware version and revision:

```c
char version, revision;
int rc = koala_get_firmware_version_revision(&version, &revision);

if (rc < 0) {
    fprintf(stderr, "ERROR %d: Koala did not respond correctly!\n", rc);
    return -2;
}

printf("Koala version: %c  revision: %d\n", version, revision);
```

4. Continue utilizing other functionalities and features of the Koala2.5 board based on your requirements.

### Example

Here is an example code snippet demonstrating the usage of the Koala2.5 board:

```c
#include <stdlib.h>
#include <stdio.h>
#include <time.h>
#include <string.h>
#include <limits.h>

#include <koala/koala.h> // koala library

int main(int argc, char *argv[]) {
    // Code snippet here...
    return 0;
}
```

Please refer to the Koala2.5 library documentation for more information on available functions and their usage.
