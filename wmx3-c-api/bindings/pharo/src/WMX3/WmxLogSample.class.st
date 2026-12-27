Class {
	#name : #WmxLogSample,
	#superclass : #Object,
	#instVars : [ 'bytes' ],
	#category : #WMX3
}

{ #category : 'initialization' }
WmxLogSample >> bytes: data [
	bytes := data
]

{ #category : 'accessing' }
WmxLogSample >> cycle [
	^ (bytes signedLongLongAt: 1)
]

{ #category : 'accessing' }
WmxLogSample >> commandPosition [
	^ (bytes doubleAt: 9)
]

{ #category : 'accessing' }
WmxLogSample >> actualPosition [
	^ (bytes doubleAt: 17)
]

{ #category : 'accessing' }
WmxLogSample >> commandVelocity [
	^ (bytes doubleAt: 25)
]

{ #category : 'accessing' }
WmxLogSample >> actualVelocity [
	^ (bytes doubleAt: 33)
]

{ #category : 'accessing' }
WmxLogSample >> opState [
	^ (bytes signedLongAt: 41)
]

{ #category : 'accessing' }
WmxLogSample >> detailOpState [
	^ (bytes signedLongAt: 45)
]
