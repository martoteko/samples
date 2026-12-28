# WMX3 simulated input updates

Use WMX3 3.7 Simulation and an x64 Visual Studio Developer PowerShell. The executable refuses to run if a communication session is active or the platform is not Simulation. The experiment restores both simulated input overrides at exit.

```powershell
$sdk = 'C:\Program Files\SoftServo\WMX3_37u0'
.\build.ps1 -Wmx3Sdk $sdk
.\build\motion.exe $sdk capture inject-sequence inject-batch
python -m pip install rerun-sdk==0.47.0
python to_rrd.py sim-input-batch.rrd capture/inject-sequence.csv capture/inject-batch.csv
```

The memory log samples byte 0 every engine cycle. The event field brackets each application API call with engine counter reads. The Rerun relative timeline starts at the read immediately before the first requested rising edge.

The Signals tab compares trials on elapsed time. Open a trial's tab for a table indexed by its own engine cycle counter.
Measurements lists each input file, cycle period, cycle range and row count.
