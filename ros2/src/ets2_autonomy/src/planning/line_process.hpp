#pragma once
// A child process that answers one stdout line per stdin line (the map provider, the trajectory and the neural policy
// policies of apps/sim/python/traj_policy.py). command: the whole command line; log_file: its stderr. The
// child ends at the end of its input. sim_city and the planner's neural policy child use it.
#include <memory>
#include <string>

class LineProcess {
public:
    LineProcess(const std::string& command,const std::string& log_file);
    ~LineProcess();
    LineProcess(const LineProcess&)=delete;LineProcess& operator=(const LineProcess&)=delete;
    // Writes line and a newline, returns the answer line without its line end; throws once the child stops.
    std::string ask(const std::string& line);
    // Writes line and a newline, no answer read.
    void send(const std::string& line);
    // Ends the child now: an ask() waiting on it in another thread throws.
    void terminate();
    // A command line argument quoted for CreateProcess.
    static std::string quote(const std::string& arg);
    // The client end of the named pipe \\.\pipe\<name> in place of a child; waits up to wait_s while the
    // server end does not exist yet or serves another client.
    static std::unique_ptr<LineProcess> connect(const std::string& name,double wait_s);
private:
    LineProcess();
    struct Process;std::unique_ptr<Process> process_;
};
