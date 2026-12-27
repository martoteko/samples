"Dedicated idle Simulation only. Moves axis 1 and writes output byte 0."
| speed reverse require until |
speed := WmxProfile velocity: 1000 acceleration: 10000 deceleration: 10000.
reverse := WmxProfile velocity: -200 acceleration: 10000 deceleration: 10000.
require := [ :ok :reason | ok ifFalse: [ Error signal: reason ] ].
until := [ :condition |
    | deadline |
    deadline := Time millisecondClockValue + 1000.
    [ condition value ] whileFalse: [
        require value: Time millisecondClockValue < deadline value: 'Status timeout'.
        5 milliSeconds wait ] ].
Stdio stdout print: WmxDevice new abiVersion; nextPutAll: ' '; nextPutAll: (WmxDevice new errorMessage: 65616); lf.
WmxDevice open: (OSPlatform current environment at: 'WMX3_ROOT') during: [ :device |
    | axis |
    axis := device axis: 1.
    require value: (device snapshot: #()) engineState ~= 2 value: 'Already communicating'.
    device duringCommunication: [
        | state saved |
        state := device snapshot: #(1 0).
        require value: (state engineState = 2 and: [ state emergencyStop not ]) value: 'Communication'.
        require value: (state axes first servoOn not and: [ state axes first opState = 0 ]) value: 'Not idle'.
        require value: (device readInputBit: 0 bit: 0) = (device readInputByte: 0) odd value: 'Input'.
        saved := device readOutputByte: 0.
        [
            device writeOutputByte: 0 value: 64; writeOutputBit: 0 bit: 2 value: true.
            until value: [ (device readOutputByte: 0) = 68 and: [ device readOutputBit: 0 bit: 2 ] ]
        ] ensure: [ device writeOutputByte: 0 value: saved ].
        axis clearAxisAlarm; clearAmpAlarm.
        axis withServoDo: [
            | origin previous total |
            [
                until value: [ axis status servoOn and: [ axis status ampAlarm not ] ].
                axis home; waitUntilIdle.
                until value: [ axis status homeDone and: [ axis status homeError = 0 ] ].
                origin := axis status commandPosition.
                total := 0.
                axis recordOn: 0 during: [ :recording |
                    | idle deadline |
                    deadline := Time millisecondClockValue + 5000.
                    axis moveRelative: 200 profile: speed.
                    [
                        idle := axis waitFor: 20 milliSeconds.
                        idle ifTrue: [ recording stop ].
                        recording drainDo: [ :sample |
                            previous ifNotNil: [ require value: sample cycle = (previous + 1) value: 'Missing cycle' ].
                            previous := sample cycle.
                            total := total + 1 ].
                        require value: Time millisecondClockValue < deadline value: 'Log timeout'.
                        idle
                    ] whileFalse ].
                require value: total > 0 value: 'Empty log'.
                Stdio stdout print: total; nextPutAll: ' consecutive samples'; lf.
                until value: [ (axis status commandPosition - origin - 200) abs < 1e-6 ].
                axis jog: reverse.
                until value: [ axis status commandVelocity < 0 ].
                axis stop; waitUntilIdle; moveAbsolute: origin profile: speed.
                10 milliSeconds wait.
                axis pause.
                until value: [ axis status motionPaused and: [ axis status commandVelocity = 0 ] ].
                axis resume; waitUntilIdle.
                until value: [ (axis status commandPosition - origin) abs < 1e-6 ]
            ] ifCurtailed: [ axis stop; waitUntilIdle ] ] ] ].
Stdio stdout nextPutAll: 'PASS'; lf.
