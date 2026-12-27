open Wmx3c.FSharp

[<EntryPoint>]
let main args =
    match args with
    | [| path |] ->
        match Wmx.withDevice path (Wmx.axisStatus 0u) with
        | Ok s ->
            printfn "axis 0 command=%g actual=%g" s.CommandPosition s.ActualPosition
            0
        | Error e ->
            eprintfn "%s" e.Message
            1
    | _ -> eprintfn "Usage: status SDK_DIR"; 2
