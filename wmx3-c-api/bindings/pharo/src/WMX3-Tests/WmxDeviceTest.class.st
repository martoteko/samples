Class {
    #name : #WmxDeviceTest,
    #superclass : #TestCase,
    #category : #'WMX3-Tests'
}

{ #category : 'tests' }
WmxDeviceTest >> testABI [
    self assert: WmxDevice new abiVersion equals: 1.
    self deny: (WmxDevice new errorMessage: 65616) isEmpty
]

{ #category : 'tests' }
WmxDeviceTest >> testInvalidArguments [
    | device |
    device := WmxDevice new.
    self should: [ device open: '' ] raise: Error.
    self should: [ device axis: 128 ] raise: Error.
    self should: [ device writeOutputByte: 0 value: 256 ] raise: Error.
    self should: [ device copy ] raise: Error.
    self should: [ device check: -3 ] raise: WmxError withExceptionDo: [ :e |
        self assert: e code equals: -3 ]
]

{ #category : 'tests' }
WmxDeviceTest >> testProfile [
    | speed |
    speed := WmxProfile velocity: -200 acceleration: 1000 deceleration: 500.
    self assert: speed bytes size equals: 24.
    self assert: (speed bytes doubleAt: 17) equals: 500.0
]

{ #category : 'tests' }
WmxDeviceTest >> testSimulationScope [
    | saved done rejected |
    done := Semaphore new.
    rejected := false.
    self should: [
        WmxDevice open: (OSPlatform current environment at: 'WMX3_ROOT') during: [ :device |
            saved := device.
            [ [ [ device handle ] on: Error do: [ :e | rejected := e messageText = 'Wrong process' ] ]
                ensure: [ done signal ] ] fork.
            done wait.
            self assert: rejected.
            self assert: (device snapshot: #(0)) axes size equals: 1.
            ZeroDivide signal ]
    ] raise: ZeroDivide.
    self should: [ saved handle ] raise: Error withExceptionDo: [ :e |
        self assert: e messageText equals: 'Closed device' ].
    saved close
]
