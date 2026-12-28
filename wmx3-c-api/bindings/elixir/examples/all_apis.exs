Code.require_file("../session.exs", __DIR__)

{:ok, total} = Session.run(fn port ->
  with {:ok, 0} <- Session.call(port, "prepare"),
       {:ok, 0} <- Session.call(port, "record"),
       {:ok, 0} <- Session.call(port, "relative 200"),
       {:ok, n} <- Session.collect(port, System.monotonic_time(:millisecond) + 10_000),
       {:ok, 0} <- Session.call(port, "return_home") do
    {:ok, n}
  end
end)
IO.puts("#{total} consecutive samples, PASS")
