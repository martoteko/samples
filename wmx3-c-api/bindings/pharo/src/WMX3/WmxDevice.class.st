Class {
	#name : #WmxDevice,
	#superclass : #Object,
	#instVars : [ 'library', 'pointer', 'owner', 'session' ],
	#category : #WMX3
}

{ #category : 'instance creation' }
WmxDevice class >> open: sdkDirectory during: aBlock [
	| device |
	device := self new open: sdkDirectory.
	^ [ aBlock value: device ] ensure: [ device close ]
]

{ #category : 'initialization' }
WmxDevice >> initialize [
	super initialize.
	library := WmxLibrary uniqueInstance
]

{ #category : 'accessing' }
WmxDevice >> abiVersion [
	^ library abiVersion
]

{ #category : 'accessing' }
WmxDevice >> errorMessage: code [
	| text |
	text := ByteArray new: 256.
	(library errorMessage: code buffer: text capacity: text size) = 0
	    ifFalse: [ ^ 'Unknown error' ].
	^ (text copyFrom: 1 to: (text indexOf: 0) - 1) utf8Decoded
]

{ #category : 'private' }
WmxDevice >> check: code [
	code = 0 ifFalse: [
	    WmxError new code: code; signal: code asString, ' ', (self errorMessage: code) ]
]

{ #category : 'lifecycle' }
WmxDevice >> open: path [
	| out |
	session ifNotNil: [ self error: 'Use a new device for each connection' ].
	(self abiVersion = 1 and: [ ExternalAddress wordSize = 8 ]) ifFalse: [ self error: 'Expected ABI v1, 64-bit' ].
	(path isEmpty or: [ path includes: Character null ]) ifTrue: [ self error: 'Invalid SDK path' ].
	out := ByteArray new: 8.
	self check: (library open: path flags: 0 timeoutMs: 5000 out: out).
	pointer := ExternalAddress fromAddress: (out unsignedLongLongAt: 1).
	session := Smalltalk session.
	owner := Processor activeProcess
]

{ #category : 'private' }
WmxDevice >> handle [
	pointer ifNil: [ self error: 'Closed device' ].
	session == Smalltalk session ifFalse: [ self error: 'Expired image session' ].
	owner == Processor activeProcess ifFalse: [ self error: 'Wrong process' ].
	^ pointer
]

{ #category : 'lifecycle' }
WmxDevice >> close [
	| ptr |
	pointer ifNil: [ ^ self ].
	ptr := self handle.
	pointer := owner := nil.
	self check: (library close: ptr)
]

{ #category : 'accessing' }
WmxDevice >> axis: index [
	self unsigned: index maximum: 127.
	^ WmxAxis new device: self index: index
]

{ #category : 'private' }
WmxDevice >> unsigned: n maximum: limit [
	(n isInteger and: [ n between: 0 and: limit ]) ifFalse: [ self error: 'Integer out of range' ].
	^ n
]

{ #category : 'accessing' }
WmxDevice >> snapshot: indices [
	| ids state states |
	self unsigned: indices size maximum: 128.
	ids := ByteArray new: (indices size max: 1) * 4.
	indices doWithIndex: [ :n :i | ids unsignedLongAt: (i - 1) * 4 + 1 put: (self unsigned: n maximum: 127) ].
	state := ByteArray new: 24.
	states := ByteArray new: (indices size max: 1) * 96.
	self check: (library getStatus: self handle outStatus: state axes: ids count: indices size outAxes: states).
	^ WmxStatus new bytes: state; axes: (indices asArray collectWithIndex: [ :n :i |
	    WmxAxisStatus new bytes: (states copyFrom: (i - 1) * 96 + 1 to: i * 96) ]); yourself
]

{ #category : 'private' }
WmxDevice >> statusOf: index [
	| data |
	data := ByteArray new: 96.
	self check: (library getAxisStatus: self handle axis: index out: data).
	^ WmxAxisStatus new bytes: data
]

{ #category : 'communication' }
WmxDevice >> startCommunication [
	self check: (library startCommunication: self handle timeoutMs: 5000)
]

{ #category : 'communication' }
WmxDevice >> stopCommunication [
	self check: (library stopCommunication: self handle timeoutMs: 5000)
]

{ #category : 'communication' }
WmxDevice >> duringCommunication: aBlock [
	^ [ self startCommunication. aBlock value ] ensure: [ self stopCommunication ]
]

{ #category : 'io' }
WmxDevice >> readInputBit: address bit: bit [
	| out |
	self unsigned: address maximum: 16rFFFFFFFF.
	self unsigned: bit maximum: 7.
	out := ByteArray new: 1.
	self check: (library readInputBit: self handle address: address bit: bit out: out).
	^ (out at: 1) ~= 0
]

{ #category : 'io' }
WmxDevice >> readInputByte: address [
	| out |
	self unsigned: address maximum: 16rFFFFFFFF.
	out := ByteArray new: 1.
	self check: (library readInputByte: self handle address: address out: out).
	^ (out at: 1)
]

{ #category : 'io' }
WmxDevice >> readOutputBit: address bit: bit [
	| out |
	self unsigned: address maximum: 16rFFFFFFFF.
	self unsigned: bit maximum: 7.
	out := ByteArray new: 1.
	self check: (library readOutputBit: self handle address: address bit: bit out: out).
	^ (out at: 1) ~= 0
]

{ #category : 'io' }
WmxDevice >> writeOutputBit: address bit: bit value: value [
	self unsigned: address maximum: 16rFFFFFFFF.
	self unsigned: bit maximum: 7.
	self check: (library writeOutputBit: self handle address: address bit: bit value: value asBit)
]

{ #category : 'io' }
WmxDevice >> readOutputByte: address [
	| out |
	self unsigned: address maximum: 16rFFFFFFFF.
	out := ByteArray new: 1.
	self check: (library readOutputByte: self handle address: address out: out).
	^ (out at: 1)
]

{ #category : 'io' }
WmxDevice >> writeOutputByte: address value: value [
	self unsigned: address maximum: 16rFFFFFFFF.
	self check: (library writeOutputByte: self handle address: address value: (self unsigned: value maximum: 255))
]

{ #category : 'private' }
WmxDevice >> library [
	^ library
]

{ #category : 'copying' }
WmxDevice >> postCopy [
    self error: 'Device handles cannot be copied'
]
