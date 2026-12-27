(asdf:defsystem "wmx3c"
  :description "SBCL bindings for the WMX3 C ABI v1"
  :depends-on ("cffi")
  :serial t
  :components ((:file "ffi") (:file "api")))
