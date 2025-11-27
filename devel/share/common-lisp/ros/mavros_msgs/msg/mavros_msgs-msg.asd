
(cl:in-package :asdf)

(defsystem "mavros_msgs-msg"
  :depends-on (:roslisp-msg-protocol :roslisp-utils :geometry_msgs-msg
               :std_msgs-msg
)
  :components ((:file "_package")
    (:file "AttitudeTarget" :depends-on ("_package_AttitudeTarget"))
    (:file "_package_AttitudeTarget" :depends-on ("_package"))
    (:file "State" :depends-on ("_package_State"))
    (:file "_package_State" :depends-on ("_package"))
  ))