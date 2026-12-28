defmodule Session do
  @exe Path.expand("../sim-session/build/port", __DIR__)

  def run(fun) do
    port = Port.open({:spawn_executable, @exe}, [:binary, :exit_status, {:line, 128}])
    try do
      with {:ok, 0} <- call(port, "open"), do: fun.(port)
    catch
      kind, reason ->
        report(close(port))
        :erlang.raise(kind, reason, __STACKTRACE__)
    else
      {:error, _} = failure ->
        report(close(port))
        failure

      result ->
        with :ok <- close(port), do: result
    end
  end

  defp close(port) do
    if Port.info(port) do
      with {:ok, 0} <- call(port, "close"), do: :ok
    else
      :ok
    end
  end

  # The first failure goes to the caller. A cleanup failure after it goes to stderr.
  defp report(:ok), do: :ok
  defp report(failure), do: IO.puts(:stderr, "cleanup failed: #{inspect(failure)}")

  def call(port, command) do
    true = not String.contains?(command, ["\n", "\r"])
    Port.command(port, [command, "\n"])
    receive do
      {^port, {:data, {:eol, data}}} ->
        case String.to_integer(data) do
          code when code < 0 -> {:error, {command, code}}
          value -> {:ok, value}
        end
      {^port, {:exit_status, status}} -> {:error, {:exit, status}}
    after
      30_000 ->
        Port.close(port)
        {:error, :disconnected}
    end
  end

  def decode({:ok, 0}), do: :idle
  def decode({:ok, 1}), do: :timeout
  def decode({:error, _} = failure), do: failure

  def collect(port, deadline, count \\ 0) do
    case decode(call(port, "poll")) do
      :timeout ->
        with {:ok, n} <- drain(port, deadline, count), do: collect(port, deadline, n)
      :idle ->
        with {:ok, 0} <- call(port, "stop_log"), do: drain(port, deadline, count)
      {:error, _} = failure -> failure
    end
  end

  defp drain(port, deadline, count) do
    if System.monotonic_time(:millisecond) >= deadline do
      {:error, :recording_timeout}
    else
      case call(port, "drain") do
        {:ok, 0} -> {:ok, count}
        {:ok, n} -> drain(port, deadline, count + n)
        {:error, _} = failure -> failure
      end
    end
  end
end
