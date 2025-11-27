
(cl:in-package :asdf)

(defsystem "mavros_msgs-srv"
  :depends-on (:roslisp-msg-protocol :roslisp-utils )
  :components ((:file "_package")
    (:file "CommandBool" :depends-on ("_package_CommandBool"))
    (:file "_package_CommandBool" :depends-on ("_package"))
    (:file "SetMode" :depends-on ("_package_SetMode"))
    (:file "_package_SetMode" :depends-on ("_package"))
  ))