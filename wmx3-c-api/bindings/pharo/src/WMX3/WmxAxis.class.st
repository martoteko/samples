Class {
	#name : #WmxAxis,
	#superclass : #Object,
	#instVars : [ 'device', 'index' ],
	#category : #WMX3
}

{ #category : 'initialization' }
WmxAxis >> device: aDevice index: anIndex [
	device := aDevice.
	index := anIndex
]

{ #category : 'accessing' }
WmxAxis >> status [
	^ device statusOf: index
]

{ #category : 'motion' }
WmxAxis >> home [
	device check: (device library home: device handle axis: index)
]

{ #category : 'motion' }
WmxAxis >> pause [
	device check: (device library pause: device handle axis: index)
]

{ #category : 'motion' }
WmxAxis >> resume [
	device check: (device library resume: device handle axis: index)
]

{ #category : 'motion' }
WmxAxis >> stop [
	device check: (device library stop: device handle axis: index)
]

{ #category : 'motion' }
WmxAxis >> clearAxisAlarm [
	device check: (device library clearAxisAlarm: device handle axis: index)
]

{ #category : 'motion' }
WmxAxis >> clearAmpAlarm [
	device check: (device library clearAmpAlarm: device handle axis: index)
]

{ #category : 'motion' }
WmxAxis >> servo: enabled [
	device check: (device library setServo: device handle axis: index on: enabled asBit timeoutMs: 5000)
]

{ #category : 'motion' }
WmxAxis >> withServoDo: aBlock [
	^ [
	    self servo: true.
	    aBlock value
	] ensure: [ self servo: false ]
]

{ #category : 'motion' }
WmxAxis >> moveAbsolute: target profile: speed [
	device check: (device library moveAbsolute: device handle axis: index target: target asFloat profile: (self profileBytes: speed))
]

{ #category : 'motion' }
WmxAxis >> moveRelative: distance profile: speed [
	device check: (device library moveRelative: device handle axis: index distance: distance asFloat profile: (self profileBytes: speed))
]

{ #category : 'motion' }
WmxAxis >> jog: speed [
	device check: (device library jog: device handle axis: index profile: (self profileBytes: speed))
]

{ #category : 'motion' }
WmxAxis >> waitFor: duration [
	| milliseconds result |
	milliseconds := duration asMilliSeconds.
	device unsigned: milliseconds maximum: 16rFFFFFFFE.
	milliseconds = 0 ifTrue: [ self error: 'Positive timeout required' ].
	result := device library wait: device handle axis: index timeoutMs: milliseconds.
	result = 65616 ifTrue: [ ^ false ].
	device check: result.
	^ true
]

{ #category : 'motion' }
WmxAxis >> waitUntilIdle [
	(self waitFor: 5 seconds) ifFalse: [ self error: 'Motion timeout' ]
]

{ #category : 'recording' }
WmxAxis >> recordOn: channel during: aBlock [
	| recording |
	device unsigned: channel maximum: 16rFFFFFFFF.
	recording := WmxRecording new.
	device check: (device library logStart: device handle channel: channel axis: index).
	^ [ aBlock value: (recording device: device) ] ensure: [ recording close ]
]

{ #category : 'private' }
WmxAxis >> profileBytes: profile [
    ((profile isKindOf: WmxProfile) and: [ profile bytes size = 24 ])
        ifFalse: [ self error: 'Expected an initialized WmxProfile' ].
    ^ profile bytes
]
