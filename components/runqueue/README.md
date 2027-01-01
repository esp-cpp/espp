# RunQueue Asynchronous Execution Component

[![Badge](https://components.espressif.com/components/espp/runqueue/badge.svg)](https://components.espressif.com/components/espp/runqueue)

The `RunQueue` component provides an implementation of a task runqueue which can
be used to run functions asynchronously and with optional relative priorities.
The runqueue itself is implemented as a priority queue of functions that is
handled within its own task. This task is just a standard `espp::Task`, so it
can be configured with custom task priority and core id (as well as stack size
and other parameters).

## Features

- `add_function()` queues a function with a priority from `MIN_PRIORITY` (the
  default) to `MAX_PRIORITY`, and returns an id for it. The function with the
  highest priority runs next.
- `remove_function()` takes a function out of the queue again, `clear_queue()`
  all of them.
- `is_function_queued()`, `queue_size()`, `get_queued_ids()` and
  `get_running_id()` tell what is waiting and what is running.
- The task starts with the object, or with `start()` if `auto_start` is false.
  `stop()` waits for the function that is running.
- `task_config` sets the name, stack size, priority and core of the task.
  Several queues can exist, for example one on each core.

## Usage

```cpp
#include <chrono>
#include <thread>

#include "logger.hpp"
#include "runqueue.hpp"

using namespace std::chrono_literals;

espp::Logger logger({.tag = "RunQueue", .level = espp::Logger::Verbosity::INFO});
auto work = [&logger](const char *name) {
  logger.info("{} starts", name);
  std::this_thread::sleep_for(100ms);
  logger.info("{} is done", name);
};

espp::RunQueue runqueue({
    .auto_start = false, // to fill the queue first
    .task_config = {.name = "runqueue", .stack_size_bytes = 4096, .priority = 5},
});

auto low_id = runqueue.add_function([&]() { work("low"); }, espp::RunQueue::MIN_PRIORITY);
runqueue.add_function([&]() { work("high"); }, espp::RunQueue::MAX_PRIORITY);
logger.info("queued: {}, low waits: {}", runqueue.queue_size(),
            runqueue.is_function_queued(low_id));

// "high" runs first, although it was added last
runqueue.start();
// functions can be added at any time
runqueue.add_function([&]() { work("later"); });
std::this_thread::sleep_for(1s);
```

All the functions of a queue run one after the other in the same task, so its
stack has to be large enough for each of them, and a long one holds up the
others. Every function has to return. The priorities only count within one
queue, they are not the priority of the task.

## Example

The [example](./example) shows how you can use the `espp::RunQueue` to schedule
functions to run asynchronously with priority ordering. You can configure the
RunQueue task so that you have different RunQueue tasks for different groups of
function priorities as well as so that you can have a RunQueue on each core if
you like.
