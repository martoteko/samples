(require :asdf)
(asdf:load-system :wmx3c)
(in-package #:wmx3c)

(defun rejected-p (fn)
  (handler-case (progn (funcall fn) nil)
    (simple-error () t)))

(assert (= 1 (abi-version)))
(assert (equal '(24 24 96 48)
               (loop for name in '(profile status axis-status log-sample)
                     collect (cffi:foreign-type-size (list :struct name)))))
(assert (handler-case (progn (open-device "") nil)
          (wmx-error (e) (= -1 (error-code e)))))
(assert (handler-case (check 65616) (wait-timeout () t)))
(format t "ABI and conditions PASS~%")

(when (uiop:command-line-arguments)
  (let ((expired nil) (old nil))
    (catch 'exit-test
      (with-device (d (first (uiop:command-line-arguments)))
        (setf expired d)
        (assert (sb-thread:join-thread
                 (sb-thread:make-thread (lambda () (rejected-p (lambda () (close-device d)))))))
        (assert (/= 2 (getf (status d) :engine-state)))
        (unwind-protect
             (progn
               (start-communication d)
               (catch 'exit-log
                 (with-recording (rec d 0 1)
                   (setf old rec)
                   (throw 'exit-log nil)))
               (with-recording (current d 0 1)
                 (assert (rejected-p (lambda () (stop-log old))))
                 (stop-log current)
                 (throw 'exit-test nil)))
          (stop-communication d))))
    (assert (rejected-p (lambda () (status expired))))
    (format t "Thread and non-local exit PASS~%")))
