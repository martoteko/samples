using Wmx3c;

if (args.Length != 1) throw new ArgumentException("Usage: status SDK_DIR");
using var device = new Device(args[0]);
var axis = device.GetAxisStatus(0);
Console.WriteLine($"axis 0 command={axis.CommandPosition} actual={axis.ActualPosition}");
