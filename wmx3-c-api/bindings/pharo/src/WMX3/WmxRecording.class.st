Class {
	#name : #WmxRecording,
	#superclass : #Object,
	#instVars : [ 'device', 'buffer' ],
	#category : #WMX3
}

{ #category : 'initialization' }
WmxRecording >> device: aDevice [
	device := aDevice.
	buffer := ByteArray new: 4800
]

{ #category : 'lifecycle' }
WmxRecording >> stop [
	device check: (device library logStop: device handle)
]

{ #category : 'lifecycle' }
WmxRecording >> close [
	| result connection |
	device ifNil: [ ^ self ].
	connection := device.
	result := device library logClose: device handle.
	device := nil.
	connection check: result
]

{ #category : 'reading' }
WmxRecording >> nextBatch [
	| count overflow |
	count := ByteArray new: 4.
	overflow := ByteArray new: 4.
	device check: (device library logRead: device handle samples: buffer capacity: 100 count: count overflow: overflow).
	(overflow unsignedLongAt: 1) = 0 ifFalse: [ self error: 'Log overflow' ].
	^ (1 to: (count unsignedLongAt: 1)) collect: [ :i |
	    WmxLogSample new bytes: (buffer copyFrom: (i - 1) * 48 + 1 to: i * 48) ]
]

{ #category : 'reading' }
WmxRecording >> drainDo: aBlock [
	| batch |
	[ batch := self nextBatch. batch notEmpty ] whileTrue: [ batch do: aBlock ]
]

{ #category : 'copying' }
WmxRecording >> postCopy [
    self error: 'Recordings cannot be copied'
]
