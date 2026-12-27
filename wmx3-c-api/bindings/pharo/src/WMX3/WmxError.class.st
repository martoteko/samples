Class {
	#name : #WmxError,
	#superclass : #Error,
	#instVars : [ 'code' ],
	#category : #WMX3
}

{ #category : 'accessing' }
WmxError >> code [
	^ code
]

{ #category : 'accessing' }
WmxError >> code: anInteger [
	code := anInteger
]
