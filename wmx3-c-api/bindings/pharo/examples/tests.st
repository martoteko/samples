| result |
(TonelReader on: 'src' asFileReference fileName: 'WMX3-Tests') version load.
result := (Smalltalk globals at: #WmxDeviceTest) suite run.
Stdio stdout nextPutAll: result printString; lf.
result hasPassed ifFalse: [ Error signal: result defects printString ].
