with Ada.Command_Line;
with Ada.Text_IO;
with WMX; use WMX;

procedure Show_Status is
   D : Device;
   Engine : Status;
   Data : States (1 .. 1);
begin
   Open (D, Ada.Command_Line.Argument (1));
   Get_Status (D, (1 => 0), Engine, Data);
   Ada.Text_IO.Put_Line ("Engine" & Engine.Engine_State'Image &
                         " axis 0 position" & Data (1).Actual_Position'Image);
   Close (D);
end Show_Status;
