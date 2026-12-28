Code.require_file("session.exs", __DIR__)
:idle = Session.decode({:ok, 0})
:timeout = Session.decode({:ok, 1})
{:error, {"poll", -65552}} = Session.decode({:error, {"poll", -65552}})
