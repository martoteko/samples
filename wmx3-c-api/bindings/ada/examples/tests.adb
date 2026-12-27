with Ada.Text_IO;
with Interfaces; use Interfaces;
with WMX; use WMX;
with WMX_Checks; use WMX_Checks;

procedure Tests is
   D : Device;
begin
   pragma Assert (ABI_Version = 1);
   pragma Assert (Classify_Wait (0) = Completed and Classify_Wait (65616) = Timeout
                  and Classify_Wait (-1) = Failed);
   pragma Assert (Profile'Object_Size = 24 * 8 and Status'Object_Size = 24 * 8
                  and Axis_Status'Object_Size = 96 * 8 and Log_Sample'Object_Size = 48 * 8);
   pragma Assert (not Consecutive (Integer_64'Last, Integer_64'First));
   pragma Assert (Consecutive (0, 1) and not Consecutive (1, 3));
   pragma Assert (not Ready (True, True, True, True, False, True));
   for Value in Byte loop
      for Bit in Bit_Index loop
         for On in Boolean loop
            declare
               Result : constant Byte := Set_Bit (Value, Bit, On);
            begin
               pragma Assert (((Result and 2 ** Bit) /= 0) = On);
            end;
         end loop;
      end loop;
   end loop;
   begin
      Open (D, "");
      raise Program_Error with "Empty SDK path accepted";
   exception
      when WMX_Error => null;
   end;
   Close (D);
   begin
      Start_Communication (D);
      raise Constraint_Error with "Closed device accepted";
   exception
      when Program_Error => null;
   end;
   Ada.Text_IO.Put_Line ("PASS");
end Tests;
