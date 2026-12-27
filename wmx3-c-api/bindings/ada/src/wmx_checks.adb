package body WMX_Checks with SPARK_Mode is
   function Set_Bit (Value : Unsigned_8; Bit : Bit_Index; Enabled : Boolean)
     return Unsigned_8
   is
      Mask : constant Unsigned_8 := 2 ** Bit;
   begin
      return (if Enabled then Value or Mask else Value and not Mask);
   end Set_Bit;
end WMX_Checks;
