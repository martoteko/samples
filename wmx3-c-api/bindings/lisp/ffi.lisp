(defpackage #:wmx3c
  (:use #:cl)
  (:export #:abi-version #:error-message #:wmx-error #:error-code #:wait-timeout
           #:with-device #:open-device #:close-device #:start-communication
           #:stop-communication #:status #:axis-status #:set-servo
           #:clear-axis-alarm #:clear-amp-alarm #:home #:move-absolute
           #:move-relative #:jog #:pause #:resume #:stop #:wait-for-idle
           #:read-input-bit #:read-input-byte #:read-output-bit #:read-output-byte
           #:write-output-bit #:write-output-byte #:with-recording #:stop-log #:read-log))

(in-package #:wmx3c)

(cffi:define-foreign-library wmx3c
  (:unix "libwmx3c.so.1")
  (:windows "wmx3c.dll"))
(cffi:use-foreign-library wmx3c)

(cffi:defcstruct profile
  (:velocity :double)
  (:acceleration :double)
  (:deceleration :double))

(cffi:defcstruct status
  (:cycle :int64)
  (:cycle-time-ms :double)
  (:engine-state :int32)
  (:emergency-stop :uint32))

(cffi:defcstruct axis-status
  (:command-position :double)
  (:actual-position :double)
  (:command-velocity :double)
  (:actual-velocity :double)
  (:op-state :int32)
  (:detail-op-state :int32)
  (:amp-alarm-code :int32)
  (:servo-on :uint32)
  (:servo-offline :uint32)
  (:amp-alarm :uint32)
  (:following-error-alarm :uint32)
  (:encoder-delta-overflow-alarm :uint32)
  (:home-state :int32)
  (:home-error :int32)
  (:home-done :uint32)
  (:in-position :uint32)
  (:command-distribution-end :uint32)
  (:position-set :uint32)
  (:motion-complete :uint32)
  (:motion-paused :uint32))

(cffi:defcstruct log-sample
  (:cycle :int64)
  (:command-position :double)
  (:actual-position :double)
  (:command-velocity :double)
  (:actual-velocity :double)
  (:op-state :int32)
  (:detail-op-state :int32))

(cffi:defcfun ("wmx3c_abi_version" %abi-version) :uint32)

(cffi:defcfun ("wmx3c_error_message" %error-message) :int32
  (code :int32)
  (buffer :pointer)
  (capacity :uint32))

(cffi:defcfun ("wmx3c_open" %open) :int32
  (sdk-dir (:string :encoding :utf-8))
  (flags :uint32)
  (timeout-ms :uint32)
  (out :pointer))

(cffi:defcfun ("wmx3c_close" %close) :int32
  (device :pointer))

(cffi:defcfun ("wmx3c_start_communication" %start-communication) :int32
  (device :pointer)
  (timeout-ms :uint32))

(cffi:defcfun ("wmx3c_stop_communication" %stop-communication) :int32
  (device :pointer)
  (timeout-ms :uint32))

(cffi:defcfun ("wmx3c_get_status" %get-status) :int32
  (device :pointer)
  (out-status :pointer)
  (axes :pointer)
  (count :uint32)
  (out-axes :pointer))

(cffi:defcfun ("wmx3c_get_axis_status" %get-axis-status) :int32
  (device :pointer)
  (axis :uint32)
  (out :pointer))

(cffi:defcfun ("wmx3c_set_servo" %set-servo) :int32
  (device :pointer)
  (axis :uint32)
  (on :uint32)
  (timeout-ms :uint32))

(cffi:defcfun ("wmx3c_clear_axis_alarm" %clear-axis-alarm) :int32
  (device :pointer)
  (axis :uint32))

(cffi:defcfun ("wmx3c_clear_amp_alarm" %clear-amp-alarm) :int32
  (device :pointer)
  (axis :uint32))

(cffi:defcfun ("wmx3c_home" %home) :int32
  (device :pointer)
  (axis :uint32))

(cffi:defcfun ("wmx3c_move_absolute" %move-absolute) :int32
  (device :pointer)
  (axis :uint32)
  (target :double)
  (profile :pointer))

(cffi:defcfun ("wmx3c_move_relative" %move-relative) :int32
  (device :pointer)
  (axis :uint32)
  (distance :double)
  (profile :pointer))

(cffi:defcfun ("wmx3c_jog" %jog) :int32
  (device :pointer)
  (axis :uint32)
  (profile :pointer))

(cffi:defcfun ("wmx3c_pause" %pause) :int32
  (device :pointer)
  (axis :uint32))

(cffi:defcfun ("wmx3c_resume" %resume) :int32
  (device :pointer)
  (axis :uint32))

(cffi:defcfun ("wmx3c_stop" %stop) :int32
  (device :pointer)
  (axis :uint32))

(cffi:defcfun ("wmx3c_wait" %wait) :int32
  (device :pointer)
  (axis :uint32)
  (timeout-ms :uint32))

(cffi:defcfun ("wmx3c_read_input_bit" %read-input-bit) :int32
  (device :pointer)
  (address :uint32)
  (bit :uint32)
  (out :pointer))

(cffi:defcfun ("wmx3c_read_output_bit" %read-output-bit) :int32
  (device :pointer)
  (address :uint32)
  (bit :uint32)
  (out :pointer))

(cffi:defcfun ("wmx3c_write_output_bit" %write-output-bit) :int32
  (device :pointer)
  (address :uint32)
  (bit :uint32)
  (value :uint8))

(cffi:defcfun ("wmx3c_read_input_byte" %read-input-byte) :int32
  (device :pointer)
  (address :uint32)
  (out :pointer))

(cffi:defcfun ("wmx3c_read_output_byte" %read-output-byte) :int32
  (device :pointer)
  (address :uint32)
  (out :pointer))

(cffi:defcfun ("wmx3c_write_output_byte" %write-output-byte) :int32
  (device :pointer)
  (address :uint32)
  (value :uint8))

(cffi:defcfun ("wmx3c_log_start" %log-start) :int32
  (device :pointer)
  (channel :uint32)
  (axis :uint32))

(cffi:defcfun ("wmx3c_log_read" %log-read) :int32
  (device :pointer)
  (samples :pointer)
  (capacity :uint32)
  (count :pointer)
  (overflow :pointer))

(cffi:defcfun ("wmx3c_log_stop" %log-stop) :int32
  (device :pointer))

(cffi:defcfun ("wmx3c_log_close" %log-close) :int32
  (device :pointer))
