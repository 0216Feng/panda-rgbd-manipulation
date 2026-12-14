set pagination off
set confirm off
set disable-randomization off
set debuginfod enabled off
set print elements 20
set print repeats 3
set print max-depth 2
handle SIGINT stop print nopass
handle SIGTERM stop print nopass
python
import gdb, os
_panda_reported = set()
def _panda_inferior_identity(event):
    inferior = gdb.selected_inferior()
    if inferior.pid and inferior.pid not in _panda_reported:
        try:
            with open("/proc/%d/stat" % inferior.pid) as stream:
                fields = stream.read().rsplit(")", 1)[1].split()
            gdb.write("PANDA_NATIVE_TASK_INFERIOR pid=%d pgid=%s start_ticks=%s\n" %
                      (inferior.pid, fields[2], fields[19]))
            _panda_reported.add(inferior.pid)
        except Exception as error:
            gdb.write("PANDA_NATIVE_TASK_IDENTITY_ERROR %s\n" % error)
gdb.events.new_thread.connect(_panda_inferior_identity)
end
run
python
import gdb
if gdb.selected_inferior().pid:
    gdb.write("PANDA_NATIVE_TASK_STACK_BEGIN\n")
    gdb.execute("info inferiors")
    gdb.execute("thread apply all bt 32")
    gdb.execute("info sharedlibrary")
    gdb.write("PANDA_NATIVE_TASK_STACK_END\n")
    gdb.execute("kill")
else:
    gdb.write("PANDA_NATIVE_TASK_EXITED_WITHOUT_STACK\n")
end
