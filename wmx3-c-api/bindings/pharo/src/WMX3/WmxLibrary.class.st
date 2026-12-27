Class {
	#name : #WmxLibrary,
	#superclass : #FFILibrary,
	#category : #WMX3
}

{ #category : 'accessing' }
WmxLibrary >> unixLibraryName [
	^ 'libwmx3c.so.1'
]

{ #category : 'native' }
WmxLibrary >> abiVersion [
	^ self ffiCall: #( uint32 wmx3c_abi_version (  ) )
]

{ #category : 'native' }
WmxLibrary >> errorMessage: code buffer: buffer capacity: capacity [
	^ self ffiCall: #( int32 wmx3c_error_message ( int32 code, void* buffer, uint32 capacity ) )
]

{ #category : 'native' }
WmxLibrary >> open: sdkDir flags: flags timeoutMs: timeoutMs out: out [
	^ self ffiCall: #( int32 wmx3c_open ( String sdkDir, uint32 flags, uint32 timeoutMs, void* out ) )
]

{ #category : 'native' }
WmxLibrary >> close: device [
	^ self ffiCall: #( int32 wmx3c_close ( void* device ) )
]

{ #category : 'native' }
WmxLibrary >> startCommunication: device timeoutMs: timeoutMs [
	^ self ffiCall: #( int32 wmx3c_start_communication ( void* device, uint32 timeoutMs ) )
]

{ #category : 'native' }
WmxLibrary >> stopCommunication: device timeoutMs: timeoutMs [
	^ self ffiCall: #( int32 wmx3c_stop_communication ( void* device, uint32 timeoutMs ) )
]

{ #category : 'native' }
WmxLibrary >> getStatus: device outStatus: outStatus axes: axes count: count outAxes: outAxes [
	^ self ffiCall: #( int32 wmx3c_get_status ( void* device, void* outStatus, void* axes, uint32 count, void* outAxes ) )
]

{ #category : 'native' }
WmxLibrary >> getAxisStatus: device axis: axis out: out [
	^ self ffiCall: #( int32 wmx3c_get_axis_status ( void* device, uint32 axis, void* out ) )
]

{ #category : 'native' }
WmxLibrary >> setServo: device axis: axis on: on timeoutMs: timeoutMs [
	^ self ffiCall: #( int32 wmx3c_set_servo ( void* device, uint32 axis, uint32 on, uint32 timeoutMs ) )
]

{ #category : 'native' }
WmxLibrary >> clearAxisAlarm: device axis: axis [
	^ self ffiCall: #( int32 wmx3c_clear_axis_alarm ( void* device, uint32 axis ) )
]

{ #category : 'native' }
WmxLibrary >> clearAmpAlarm: device axis: axis [
	^ self ffiCall: #( int32 wmx3c_clear_amp_alarm ( void* device, uint32 axis ) )
]

{ #category : 'native' }
WmxLibrary >> home: device axis: axis [
	^ self ffiCall: #( int32 wmx3c_home ( void* device, uint32 axis ) )
]

{ #category : 'native' }
WmxLibrary >> moveAbsolute: device axis: axis target: target profile: profile [
	^ self ffiCall: #( int32 wmx3c_move_absolute ( void* device, uint32 axis, double target, void* profile ) )
]

{ #category : 'native' }
WmxLibrary >> moveRelative: device axis: axis distance: distance profile: profile [
	^ self ffiCall: #( int32 wmx3c_move_relative ( void* device, uint32 axis, double distance, void* profile ) )
]

{ #category : 'native' }
WmxLibrary >> jog: device axis: axis profile: profile [
	^ self ffiCall: #( int32 wmx3c_jog ( void* device, uint32 axis, void* profile ) )
]

{ #category : 'native' }
WmxLibrary >> pause: device axis: axis [
	^ self ffiCall: #( int32 wmx3c_pause ( void* device, uint32 axis ) )
]

{ #category : 'native' }
WmxLibrary >> resume: device axis: axis [
	^ self ffiCall: #( int32 wmx3c_resume ( void* device, uint32 axis ) )
]

{ #category : 'native' }
WmxLibrary >> stop: device axis: axis [
	^ self ffiCall: #( int32 wmx3c_stop ( void* device, uint32 axis ) )
]

{ #category : 'native' }
WmxLibrary >> wait: device axis: axis timeoutMs: timeoutMs [
	^ self ffiCall: #( int32 wmx3c_wait ( void* device, uint32 axis, uint32 timeoutMs ) )
]

{ #category : 'native' }
WmxLibrary >> readInputBit: device address: address bit: bit out: out [
	^ self ffiCall: #( int32 wmx3c_read_input_bit ( void* device, uint32 address, uint32 bit, void* out ) )
]

{ #category : 'native' }
WmxLibrary >> readOutputBit: device address: address bit: bit out: out [
	^ self ffiCall: #( int32 wmx3c_read_output_bit ( void* device, uint32 address, uint32 bit, void* out ) )
]

{ #category : 'native' }
WmxLibrary >> writeOutputBit: device address: address bit: bit value: value [
	^ self ffiCall: #( int32 wmx3c_write_output_bit ( void* device, uint32 address, uint32 bit, uint8 value ) )
]

{ #category : 'native' }
WmxLibrary >> readInputByte: device address: address out: out [
	^ self ffiCall: #( int32 wmx3c_read_input_byte ( void* device, uint32 address, void* out ) )
]

{ #category : 'native' }
WmxLibrary >> readOutputByte: device address: address out: out [
	^ self ffiCall: #( int32 wmx3c_read_output_byte ( void* device, uint32 address, void* out ) )
]

{ #category : 'native' }
WmxLibrary >> writeOutputByte: device address: address value: value [
	^ self ffiCall: #( int32 wmx3c_write_output_byte ( void* device, uint32 address, uint8 value ) )
]

{ #category : 'native' }
WmxLibrary >> logStart: device channel: channel axis: axis [
	^ self ffiCall: #( int32 wmx3c_log_start ( void* device, uint32 channel, uint32 axis ) )
]

{ #category : 'native' }
WmxLibrary >> logRead: device samples: samples capacity: capacity count: count overflow: overflow [
	^ self ffiCall: #( int32 wmx3c_log_read ( void* device, void* samples, uint32 capacity, void* count, void* overflow ) )
]

{ #category : 'native' }
WmxLibrary >> logStop: device [
	^ self ffiCall: #( int32 wmx3c_log_stop ( void* device ) )
]

{ #category : 'native' }
WmxLibrary >> logClose: device [
	^ self ffiCall: #( int32 wmx3c_log_close ( void* device ) )
]
