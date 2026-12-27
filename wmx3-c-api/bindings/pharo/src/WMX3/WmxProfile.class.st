Class {
	#name : #WmxProfile,
	#superclass : #Object,
	#instVars : [ 'bytes' ],
	#category : #WMX3
}

{ #category : 'instance creation' }
WmxProfile class >> velocity: velocity acceleration: acceleration deceleration: deceleration [
	^ self new initializeValues: { velocity. acceleration. deceleration }
]

{ #category : 'initialization' }
WmxProfile >> initializeValues: values [
	bytes := ByteArray new: 24.
	values doWithIndex: [ :v :i | bytes doubleAt: (i - 1) * 8 + 1 put: v asFloat ]
]

{ #category : 'private' }
WmxProfile >> bytes [
	^ bytes
]
