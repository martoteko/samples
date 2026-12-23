# WMX3 motion scenarios in simulation

This C++ sample runs eight small comparisons of WMX3 motion APIs and records every engine cycle. It checks the loaded platform before starting communication and requires Simulation as the only platform.

Use Windows, WMX3 3.7.0.0 Windows Edition with Simulation selected, and an x64 Visual Studio Developer PowerShell with the **Desktop development with C++** workload and Windows SDK installed. Stop any existing WMX3 communication session before running the sample.

```powershell
$sdk = 'C:\Program Files\SoftServo\WMX3_37u0'
.\build.ps1 -Wmx3Sdk $sdk
.\build\motion.exe $sdk release-jog release-jog.csv
```

Keep the copied `IMDll.dll` beside the executable. Each run needs a new CSV name.

| Case for `to_rrd.py` | Modes | Compares |
| --- | --- | --- |
| `sync-slave-command` | `slave-startpos`, `slave-stop`, `slave-phase` | Commanding a slave axis directly |
| `sync-release` | `release-cruise`, `release-decel`, `release-jog` | `ResolveSync` and `SyncToJog` during motion |
| `sync-start-moving` | `start-idle`, `start-moving`, `start-gear` | Starting sync at rest and during motion |
| `superimpose-stop` | `overlay-full`, `overlay-stop-base`, `overlay-stop-extra` | `Stop` and `StopSuperimpose` |
| `same-time-override` | `same-time-plain`, `same-time-before`, `same-time-after` | Speed override with `SameTimeCompletion` |
| `override-acceleration` | `override-scurve`, `override-mat` | Speed override during acceleration |
| `motion-gap` | `gap-app`, `gap-buffer`, `gap-poll`, `gap-app-load`, `gap-buffer-load` | Idle cycles between consecutive moves |
| `soft-limit` | `limit-dec`, `limit-slowdec`, `limit-not-homed` | Target beyond a software limit |

The `-load` modes pin the calling thread to one logical processor and run four busy threads on it for about one second.

Convert the CSV files of one case to a Rerun recording:

```powershell
python -m pip install rerun-sdk==0.47.0
python to_rrd.py sync-release . sync-release.rrd
```

`motion-gap` reads the first of the repeated runs, named `gap-app-1.csv` and so on:

```powershell
foreach ($mode in 'gap-app', 'gap-buffer', 'gap-poll', 'gap-app-load', 'gap-buffer-load') {
    foreach ($i in 1..5) { .\build\motion.exe $sdk $mode "$mode-$i.csv" }
}
python to_rrd.py motion-gap . motion-gap.rrd
```

The CSV holds command and feedback positions relative to the start, command velocity, and both operation state codes for axes 0 and 1. The `event` column marks the cycles read just before and just after an API call, with its return value. These reads bracket the call and do not give the exact cycle in which the engine applied it. The program fails on buffer overflow, missing cycles, or an unexpected servo state. Limit parameters and the home status are restored at exit.
