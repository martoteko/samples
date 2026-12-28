# WMX3 wait observations

Run with WMX3 3.7 on the Simulation platform. The executable refuses a non-Simulation platform or an existing communication session. Build in x64 Visual Studio Developer PowerShell.

```powershell
$sdk = 'C:\Program Files\SoftServo\WMX3_37u0'
.\build.ps1 -Wmx3Sdk $sdk
.\build\motion.exe $sdk capture wait-budget-20 wait-budget-2000 wait-condition-idle wait-condition-started wait-condition-override-ready
python -m pip install rerun-sdk==0.47.0
python to_rrd.py wait-budget.rrd capture/wait-budget-20.csv capture/wait-budget-2000.csv
python to_rrd.py wait-start-conditions.rrd capture/wait-condition-idle.csv capture/wait-condition-started.csv capture/wait-condition-override-ready.csv
```

The CSV cycle is the engine cycle. API calls are bracketed by status reads. Return events mark the first cycle observed after each call. The engine and application are asynchronous.

The Signals tab compares trials on elapsed time. Open a trial's tab for a table indexed by its own engine cycle counter.
Measurements lists each input file, cycle period, cycle range and row count.
