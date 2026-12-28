{-# LANGUAGE BangPatterns #-}
import Session
import GHC.Clock (getMonotonicTimeNSec)
import Control.Monad (when)

recordMove :: IO Int
recordMove = do
    record
    relative 200
    start <- getMonotonicTimeNSec
    let readAll !n = do
            now <- getMonotonicTimeNSec
            when (now - start >= 10000000000) (fail "Recording timeout")
            rows <- drain
            if rows == 0 then pure n else readAll (n + rows)
        loop n = do
            result <- poll
            case result of
                TimedOut -> readAll n >>= loop
                Idle -> stopLog >> readAll n
    loop 0

main :: IO ()
main = do
    total <- withSimulation $ do
        prepare
        count <- recordMove
        returnHome
        pure count
    putStrLn (show total ++ " consecutive samples, PASS")
