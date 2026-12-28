{-# LANGUAGE ForeignFunctionInterface #-}
module Session (withSimulation, prepare, record, relative, poll, Wait(..),
                drain, stopLog, returnHome, decode) where

import Control.Exception (bracket_)
import Foreign.C.Types

foreign import ccall safe "sim_open" openC :: IO CInt
foreign import ccall safe "sim_prepare" prepareC :: IO CInt
foreign import ccall safe "sim_record" recordC :: IO CInt
foreign import ccall safe "sim_relative" relativeC :: CDouble -> IO CInt
foreign import ccall safe "sim_poll" pollC :: CInt -> IO CInt
foreign import ccall safe "sim_drain" drainC :: IO CInt
foreign import ccall safe "sim_stop_log" stopC :: IO CInt
foreign import ccall safe "sim_return_home" homeC :: IO CInt
foreign import ccall safe "sim_close" closeC :: IO CInt

check :: CInt -> IO ()
check 0 = pure ()
check rc = fail ("Simulation error " ++ show rc)

withSimulation :: IO a -> IO a
withSimulation = bracket_ (openC >>= check) (closeC >>= check)

data Wait = Idle | TimedOut deriving (Eq, Show)

decode :: CInt -> Either CInt Wait
decode 0 = Right Idle
decode 1 = Right TimedOut
decode rc = Left rc

poll :: IO Wait
poll = pollC 20 >>= either (fail . show) pure . decode

prepare, record, stopLog, returnHome :: IO ()
prepare = prepareC >>= check
record = recordC >>= check
stopLog = stopC >>= check
returnHome = homeC >>= check

relative :: Double -> IO ()
relative distance = relativeC (realToFrac distance) >>= check

drain :: IO Int
drain = do
    n <- drainC
    if n < 0 then fail (show n) else pure (fromIntegral n)
