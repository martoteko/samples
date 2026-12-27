// Dedicated idle Simulation only. Moves axis 1 and changes output byte 0.
open System
open System.Diagnostics
open System.Threading
open Wmx3c
open Wmx3c.FSharp

let axis = 1u
let timeout = 5000u
let profile = Profile(1000., 10000., 10000.)

let until label ready dev =
    let timer = Stopwatch.StartNew()
    let rec loop () =
        if timer.ElapsedMilliseconds >= 1000L then raise (TimeoutException label)
        Thread.Sleep 5
        let state = dev |> Wmx.axisStatus axis
        if ready state then state else loop ()
    loop ()

let atPosition target =
    until "position" (fun s -> s.OpState = Device.Idle && abs (s.CommandPosition - target) < 1e-6)
    >> ignore

let digitalIO dev =
    if Wmx.inputBit 0u 0u dev <> (Wmx.inputByte 0u dev &&& 1uy <> 0uy) then
        failwith "Input mismatch"
    let saved = Wmx.outputByte 0u dev
    try
        dev |> Wmx.writeByte 0u 0x40uy
        dev |> Wmx.writeBit 0u 2u true
        let updated _ =
            Thread.Sleep 5
            Wmx.outputByte 0u dev = 0x44uy && Wmx.outputBit 0u 2u dev
        if not (Seq.exists updated {1..200}) then failwith "Output mismatch"
    finally
        dev |> Wmx.writeByte 0u saved

let recordMove dev =
    use log = dev |> Wmx.record 0u axis
    let buffer = Array.zeroCreate<LogSample> 100
    let timer = Stopwatch.StartNew()
    dev |> Wmx.relative axis 200. profile
    let checkDeadline () =
        if timer.ElapsedMilliseconds >= 5000L then raise (TimeoutException "Log drain")
    let verify (previous, count) (sample: LogSample) =
        checkDeadline ()
        match previous with
        | Some cycle when sample.Cycle <> cycle + 1L -> failwith "Missing cycle"
        | _ -> Some sample.Cycle, count + 1
    let drain state = Wmx.samples buffer log |> Seq.fold verify state
    let rec collect state =
        checkDeadline ()
        match dev |> Wmx.poll axis 20u with
        | TimedOut -> collect (drain state)
        | Idle ->
            Wmx.stopLog log
            drain state
    let _, total = collect (None, 0)
    if total = 0 then failwith "Empty log"
    printfn "%d consecutive samples" total

let motion dev =
    dev |> Wmx.clearAxisAlarm axis
    dev |> Wmx.clearAmpAlarm axis
    dev |> Wmx.servo axis true timeout
    dev |> until "servo" (fun s -> s.ServoOn && not s.AmpAlarm) |> ignore
    dev |> Wmx.home axis
    dev |> Wmx.wait axis timeout
    let home = dev |> until "home" (fun s -> s.HomeDone && s.HomeError = 0 && s.OpState = Device.Idle)
    recordMove dev
    dev |> atPosition (home.CommandPosition + 200.)
    dev |> Wmx.jog axis (Profile(-200., 10000., 10000.))
    dev |> until "jog" (fun s -> s.CommandVelocity < 0.) |> ignore
    dev |> Wmx.stop axis
    dev |> Wmx.wait axis timeout
    dev |> Wmx.absolute axis home.CommandPosition profile
    Thread.Sleep 5
    dev |> Wmx.pause axis
    dev |> until "pause" (fun s -> s.MotionPaused && s.CommandVelocity = 0.) |> ignore
    dev |> Wmx.resume axis
    dev |> Wmx.wait axis timeout
    dev |> atPosition home.CommandPosition

let exercise dev =
    let initial, _ = dev |> Wmx.snapshot [||]
    if initial.EngineState = Device.Communicating then failwith "Simulation already communicating"
    try
        dev |> Wmx.start timeout
        let status, axes = dev |> Wmx.snapshot [|axis; 0u|]
        if status.EngineState <> Device.Communicating || status.EmergencyStop ||
           axes[0].ServoOn || axes[0].OpState <> Device.Idle then
            failwith "Expected idle simulation"
        digitalIO dev
        try
            try motion dev
            with _ ->
                try dev |> Wmx.stop axis
                finally dev |> Wmx.wait axis timeout
                reraise ()
        finally
            dev |> Wmx.servo axis false timeout
    finally
        dev |> Wmx.stopCommunication timeout

[<EntryPoint>]
let main args =
    match args with
    | [| path |] ->
        printfn "ABI %d, timeout: %s" (Wmx.abiVersion ()) (Wmx.errorMessage Device.WaitTimeout)
        match Wmx.withDevice path exercise with
        | Ok () -> printfn "PASS"; 0
        | Error e -> eprintfn "%s" e.Message; 1
    | _ -> eprintfn "Usage: all_apis SDK_DIR"; 2
