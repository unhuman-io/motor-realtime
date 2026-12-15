// NamedLock between programs: turns, a program that ends with it, one that is stopped
// with it, and the lock that is kept.
#ifdef NDEBUG
#undef NDEBUG
#endif
#include "motor.h"

#include <cassert>
#include <signal.h>
#include <sys/ipc.h>
#include <sys/sem.h>
#include <sys/wait.h>
#include <unistd.h>

using namespace obot;

static double seconds() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

// A program that takes the lock, says so, and keeps it until it is killed.
static pid_t holder(const std::string& name, bool keep) {
    int ready[2];
    assert(pipe(ready) == 0);
    pid_t pid = fork();
    if (pid == 0) {
        NamedLock lock(name);
        bool locked = keep ? lock.try_lock() : lock.lock();
        (void)!write(ready[1], locked ? "y" : "n", 1);
        pause();
        _exit(0);
    }
    char c = 0;
    assert(read(ready[0], &c, 1) == 1 && c == 'y');
    close(ready[0]);
    close(ready[1]);
    return pid;
}

static void end(pid_t pid) {
    kill(pid, SIGKILL);
    waitpid(pid, nullptr, 0);
}

int main() {
    NamedLock lock("test.named_lock");
    assert(lock.lock());
    lock.unlock();

    // another program has it: no lock in 300 ms. When that one is killed, it is free.
    pid_t other = holder("test.named_lock", false);
    double start = seconds();
    assert(!lock.lock(std::chrono::milliseconds(300)));
    assert(seconds() - start > .29);
    // after that it is not waited for
    start = seconds();
    assert(!lock.lock());
    assert(seconds() - start < .25);
    end(other);
    assert(lock.lock());
    lock.unlock();

    // it waits its turn again: for a program that has it for 100 ms
    other = holder("test.named_lock", false);
    start = seconds();
    pid_t killer = fork();
    if (killer == 0) {
        usleep(100 * 1000);
        kill(other, SIGKILL);
        _exit(0);
    }
    {
        NamedLock::Guard guard(&lock);
        assert(guard.locked() && seconds() - start > .08);
    }
    waitpid(killer, nullptr, 0);
    waitpid(other, nullptr, 0);

    // a semaphore that is removed (systemd does, for a user that logs out) is made again
    assert(semctl(semget(NamedLock::key("test.named_lock"), 1, 0), 0, IPC_RMID) == 0);
    assert(lock.lock());
    lock.unlock();

    // the lock that is kept: another program sees whose it is
    NamedLock kept("test.named_lock.kept");
    pid_t pid = 0;
    assert(!kept.locked_by_other());
    other = holder("test.named_lock.kept", true);
    assert(kept.locked_by_other(&pid) && pid == other);
    assert(!kept.try_lock());
    end(other);
    assert(!kept.locked_by_other() && kept.try_lock());
    assert(!kept.locked_by_other());
    kept.unlock();

    // also when the semaphore was removed and it is another program that made it again
    assert(semctl(semget(NamedLock::key("test.named_lock.kept"), 1, 0), 0, IPC_RMID) == 0);
    assert(!kept.locked_by_other());
    other = holder("test.named_lock.kept", true);
    assert(kept.locked_by_other(&pid) && pid == other);
    end(other);
    assert(!kept.locked_by_other());
    return 0;
}
