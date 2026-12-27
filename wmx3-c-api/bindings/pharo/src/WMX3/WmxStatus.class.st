Class {
	#name : #WmxStatus,
	#superclass : #Object,
	#instVars : [ 'bytes', 'axes' ],
	#category : #WMX3
}

{ #category : 'initialization' }
WmxStatus >> bytes: data [
	bytes := data
]

{ #category : 'initialization' }
WmxStatus >> axes: anArray [
	axes := anArray
]

{ #category : 'accessing' }
WmxStatus >> axes [
	^ axes
]

{ #category : 'accessing' }
WmxStatus >> cycle [
	^ (bytes signedLongLongAt: 1)
]

{ #category : 'accessing' }
WmxStatus >> cycleTimeMs [
	^ (bytes doubleAt: 9)
]

{ #category : 'accessing' }
WmxStatus >> engineState [
	^ (bytes signedLongAt: 17)
]

{ #category : 'accessing' }
WmxStatus >> emergencyStop [
	^ (bytes unsignedLongAt: 21) ~= 0
]
