WmxDevice open: (OSPlatform current environment at: 'WMX3_ROOT') during: [ :device |
    | snapshot |
    snapshot := device snapshot: #(0).
    Stdio stdout
        nextPutAll: 'Engine '; print: snapshot engineState;
        nextPutAll: ' axis 0 position '; print: snapshot axes first actualPosition; lf ].
