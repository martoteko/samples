namespace Wmx3c.FSharp

open System
open Wmx3c

type Failure = { Code: int; Message: string }
type WaitOutcome = Idle | TimedOut

/// Keep all operations, including enumeration, inside the synchronous callback.
[<RequireQualifiedAccess>]
module Wmx =
    let abiVersion () = Device.AbiVersion
    let errorMessage code = Device.ErrorMessage code

    /// Convert SDK failures at a chosen boundary. Programming errors still propagate.
    let attempt action =
        try Ok (action ())
        with :? WmxException as e -> Error { Code = e.Code; Message = e.Message }

    let withDeviceOptions path (options: OpenOptions) timeoutMs action =
        attempt (fun () ->
            use device = new Device(path, options, timeoutMs)
            action device)

    let withDevice path action = withDeviceOptions path (OpenOptions()) 5000u action
    let start timeout (d: Device) = d.StartCommunication timeout
    let stopCommunication timeout (d: Device) = d.StopCommunication timeout
    let snapshot (axes: uint32 array) (d: Device) =
        let states = Array.zeroCreate<AxisStatus> axes.Length
        let status = d.GetStatus(ReadOnlySpan<uint32>(axes), Span<AxisStatus>(states))
        status, states

    let axisStatus axis (d: Device) = d.GetAxisStatus axis
    let servo axis on timeout (d: Device) = d.SetServo(axis, on, timeout)
    let clearAxisAlarm axis (d: Device) = d.ClearAxisAlarm axis
    let clearAmpAlarm axis (d: Device) = d.ClearAmpAlarm axis
    let home axis (d: Device) = d.Home axis
    let absolute axis target profile (d: Device) = d.MoveAbsolute(axis, target, profile)
    let relative axis distance profile (d: Device) = d.MoveRelative(axis, distance, profile)
    let jog axis profile (d: Device) = d.Jog(axis, profile)
    let pause axis (d: Device) = d.Pause axis
    let resume axis (d: Device) = d.Resume axis
    let stop axis (d: Device) = d.Stop axis
    let wait axis timeout (d: Device) = d.Wait(axis, timeout)
    let poll axis timeout (d: Device) =
        if d.WaitForIdle(axis, timeout) then Idle else TimedOut

    let inputBit address bit (d: Device) = d.ReadInputBit(address, bit)
    let outputBit address bit (d: Device) = d.ReadOutputBit(address, bit)
    let writeBit address bit value (d: Device) = d.WriteOutputBit(address, bit, value)
    let inputByte address (d: Device) = d.ReadInputByte address
    let outputByte address (d: Device) = d.ReadOutputByte address
    let writeByte address value (d: Device) = d.WriteOutputByte(address, value)

    let record channel axis (d: Device) = d.Record(channel, axis)
    let stopLog (log: Device.Recording) = log.Stop()
    let read (buffer: LogSample array) (log: Device.Recording) =
        let mutable overflow = false
        let count = log.Read(Span<LogSample>(buffer), &overflow)
        count, overflow

    /// Drain through the first empty read. Each yielded sample is a value copy.
    let samples (buffer: LogSample array) log =
        seq {
            let mutable reading = true
            while reading do
                let count, overflow = read buffer log
                if overflow then raise (InvalidOperationException "Log overflow")
                reading <- count > 0
                for i in 0 .. count - 1 do yield buffer[i]
        }
