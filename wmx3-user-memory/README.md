# Passing values between applications through the WMX3 user memory

This C++ sample measures two things about the user memory of the engine: whether another application can read a value as soon as the function that wrote it has returned, and whether a read can return a mixture of an old and a new update. The writer and the reader are separate processes, each with its own connection.

It is for x86_64 Linux only because it uses `fork`. It never starts communication or moves an axis, but it overwrites the user memory from address 0 to 2023, so do not run it while another application uses that memory.

```bash
sudo ../wmx3-single-axis/setup-linux.sh
./build.sh
./build/user_memory /opt/wmx3 logs block-1024-normal:1 block-8-at-1020-fast:1 block-1024-fast:1 flag-1024-fast:1
/opt/rerun-venv/bin/python to_rrd.py logs 1 user-memory.rrd
```

`:1` is the run number added to the file name. The program never overwrites a CSV.

Every mode ends in `-normal` or `-fast`. The fast modes use the functions whose names end in `Ex`.

| Mode | What it does |
| --- | --- |
| `single` | The reader reads 4 bytes each time the writer's function has returned, 5000 times. |
| `block-4`, `block-8`, `block-64`, `block-1024` | The writer keeps overwriting a block of that many bytes at address 1000 while the reader reads it 5000 times, at most once every 100 microseconds. |
| `block-8-at-1020`, `block-64-at-1024` | The same with the block at another address. |
| `flag-1024` | As `block-1024`, but a bit tells the reader that the block is complete and tells the writer that it has been read. |
| `kill` | The writer writes a new value and gets `SIGKILL`. A new application then reads it. It writes no CSV. |

Every four bytes of a block hold the same number, which grows by one with each update. `oldest` and `newest` are the smallest and largest numbers in one read, so the read was mixed when they differ.

`./build/user_memory /opt/wmx3 read` prints the 4 bytes at address 0.

It was tried with WMX3 3.7.0.0 on Ubuntu 24.04 on a virtual machine.
