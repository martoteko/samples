import Session
import Control.Monad (unless)

main :: IO ()
main = unless (map decode [0, 1, -65552] == [Right Idle, Right TimedOut, Left (-65552)])
              (fail "Unexpected wait result")
