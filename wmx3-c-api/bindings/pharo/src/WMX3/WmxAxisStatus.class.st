Class {
	#name : #WmxAxisStatus,
	#superclass : #Object,
	#instVars : [ 'bytes' ],
	#category : #WMX3
}

{ #category : 'initialization' }
WmxAxisStatus >> bytes: data [
	bytes := data
]

{ #category : 'accessing' }
WmxAxisStatus >> commandPosition [
	^ (bytes doubleAt: 1)
]

{ #category : 'accessing' }
WmxAxisStatus >> actualPosition [
	^ (bytes doubleAt: 9)
]

{ #category : 'accessing' }
WmxAxisStatus >> commandVelocity [
	^ (bytes doubleAt: 17)
]

{ #category : 'accessing' }
WmxAxisStatus >> actualVelocity [
	^ (bytes doubleAt: 25)
]

{ #category : 'accessing' }
WmxAxisStatus >> opState [
	^ (bytes signedLongAt: 33)
]

{ #category : 'accessing' }
WmxAxisStatus >> detailOpState [
	^ (bytes signedLongAt: 37)
]

{ #category : 'accessing' }
WmxAxisStatus >> ampAlarmCode [
	^ (bytes signedLongAt: 41)
]

{ #category : 'accessing' }
WmxAxisStatus >> servoOn [
	^ (bytes unsignedLongAt: 45) ~= 0
]

{ #category : 'accessing' }
WmxAxisStatus >> servoOffline [
	^ (bytes unsignedLongAt: 49) ~= 0
]

{ #category : 'accessing' }
WmxAxisStatus >> ampAlarm [
	^ (bytes unsignedLongAt: 53) ~= 0
]

{ #category : 'accessing' }
WmxAxisStatus >> followingErrorAlarm [
	^ (bytes unsignedLongAt: 57) ~= 0
]

{ #category : 'accessing' }
WmxAxisStatus >> encoderDeltaOverflowAlarm [
	^ (bytes unsignedLongAt: 61) ~= 0
]

{ #category : 'accessing' }
WmxAxisStatus >> homeState [
	^ (bytes signedLongAt: 65)
]

{ #category : 'accessing' }
WmxAxisStatus >> homeError [
	^ (bytes signedLongAt: 69)
]

{ #category : 'accessing' }
WmxAxisStatus >> homeDone [
	^ (bytes unsignedLongAt: 73) ~= 0
]

{ #category : 'accessing' }
WmxAxisStatus >> inPosition [
	^ (bytes unsignedLongAt: 77) ~= 0
]

{ #category : 'accessing' }
WmxAxisStatus >> commandDistributionEnd [
	^ (bytes unsignedLongAt: 81) ~= 0
]

{ #category : 'accessing' }
WmxAxisStatus >> positionSet [
	^ (bytes unsignedLongAt: 85) ~= 0
]

{ #category : 'accessing' }
WmxAxisStatus >> motionComplete [
	^ (bytes unsignedLongAt: 89) ~= 0
]

{ #category : 'accessing' }
WmxAxisStatus >> motionPaused [
	^ (bytes unsignedLongAt: 93) ~= 0
]
