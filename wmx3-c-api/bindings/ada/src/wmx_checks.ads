with Interfaces; use Interfaces;

package WMX_Checks with SPARK_Mode, Pure is
   subtype Axis_Id is Integer range 0 .. 127;
   subtype Bit_Index is Integer range 0 .. 7;
   subtype Milliseconds is Long_Long_Integer range 1 .. 4_294_967_294;

   type Wait_Outcome is (Completed, Timeout, Failed);
   function Classify_Wait (Code : Integer_32) return Wait_Outcome is
     (case Code is
         when 0 => Completed,
         when 65616 => Timeout,
         when others => Failed)
     with Contract_Cases =>
       (Code = 0 => Classify_Wait'Result = Completed,
        Code = 65616 => Classify_Wait'Result = Timeout,
        others => Classify_Wait'Result = Failed);

   function Ready (Communicating, Emergency, Idle, Servo, Alarm, Homed : Boolean)
     return Boolean is
     (Communicating and not Emergency and Idle and Servo and not Alarm and Homed)
     with Post => (if Ready'Result then Communicating and Idle and not Emergency
                   and not Alarm and Servo and Homed);

   function Consecutive (Previous, Current : Integer_64) return Boolean is
     (Previous < Integer_64'Last and then Current = Previous + 1)
     with Post => (if Consecutive'Result then Current > Previous);

   function Set_Bit (Value : Unsigned_8; Bit : Bit_Index; Enabled : Boolean)
     return Unsigned_8
     with Post =>
       (for all J in Bit_Index =>
          ((Set_Bit'Result and 2 ** J) /= 0) =
          (if J = Bit then Enabled else (Value and 2 ** J) /= 0));
end WMX_Checks;
