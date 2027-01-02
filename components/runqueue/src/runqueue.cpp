#include "runqueue.hpp"

using namespace espp;

RunQueue::RunQueue(const RunQueue::Config &config)
    : BaseComponent("RunQueue", config.log_level) {
  using namespace std::placeholders;
  runner_ = espp::Task::make_unique({
      .callback = std::bind(&RunQueue::task_fn, this, _1, _2, _3),
      .task_config = config.task_config,
  });
  if (config.auto_start) {
    start();
  }
}

RunQueue::~RunQueue() { stop(); }

std::size_t RunQueue::queue_size() const {
  std::unique_lock lock(queue_mutex_);
  return priority_function_queue_.size();
}

bool RunQueue::is_running() const {
  std::unique_lock lock(queue_mutex_);
  return runner_->is_running() && !stop_requested_;
}

bool RunQueue::is_called_by_function() const {
  return function_task_ == espp::Task::get_current_id();
}

void RunQueue::start() {
  logger_.debug("Starting run queue");
  if (is_called_by_function()) {
    // either it is running, or stop() was called, and this function is the last thing
    // that its task does
    logger_.warn("A function of the queue cannot start it");
    return;
  }
  // one after the other: each stop() is for the runner that it sees
  std::lock_guard start_stop_lock(start_stop_mutex_);
  if (!is_running()) {
    // wait for a function that has called stop() and is still running
    runner_->stop();
    std::unique_lock lock(queue_mutex_);
    stop_requested_ = false;
  }
  runner_->start();
}

void RunQueue::stop() {
  logger_.debug("Stopping run queue");
  const auto request_stop = [this]() {
    {
      std::unique_lock lock(queue_mutex_);
      stop_requested_ = true;
    }
    // so that the runner wakes up and exits
    queue_cv_.notify_all();
  };
  if (is_called_by_function()) {
    // The runner exits after this function. It cannot wait for itself: the next start()
    // or stop(), or the destructor, does that
    request_stop();
    return;
  }
  std::lock_guard start_stop_lock(start_stop_mutex_);
  request_stop();
  runner_->stop();
}

RunQueue::Id RunQueue::add_function(const Function &function, Priority priority) {
  // generate an Id for this function
  Id id = ++id_counter_; // pre-increment so the first id is 1
  if (id == INVALID_ID) {
    // if the id is min, then increment again. this should be rare, and only
    // happen if the id_counter_ overflows
    id = ++id_counter_;
  }
  // It is copied, and moved for the last time, before the lock: what the function has
  // captured may call this object then. For the same reason functions are destroyed
  // without the lock everywhere
  decltype(priority_function_queue_) added;
  added.insert(PriorityFunction{priority, id, function});
  auto node = added.extract(added.begin());
  std::unique_lock lock(queue_mutex_);
  // the runner takes functions from the end, so a new one goes before those of the
  // same priority: they run in the order in which they were added
  priority_function_queue_.insert(priority_function_queue_.lower_bound(node.value()),
                                  std::move(node));
  // notify the queue so that the runner wakes up and runs the function
  queue_cv_.notify_all();
  return id;
}

bool RunQueue::remove_function(RunQueue::Id id) {
  // return false if the id is invalid
  if (id == INVALID_ID) {
    logger_.debug("Cannot remove function with id: {}, it is invalid", id);
    return false;
  }
  // declared before the lock, so that it is destroyed without it, see add_function()
  decltype(priority_function_queue_)::node_type removed;
  std::unique_lock lock(queue_mutex_);
  // return false if the function is the one currently running, as we cannot
  // remove the running function
  if (id == running_id_) {
    logger_.debug("Cannot remove function with id: {}, it is running", id);
    return false;
  }
  logger_.debug("Removing function from queue with id: {}", id);
  auto it = std::find_if(priority_function_queue_.begin(), priority_function_queue_.end(),
                         [&](const auto &pf) { return pf.id == id; });
  if (it != priority_function_queue_.end()) {
    removed = priority_function_queue_.extract(it);
    return true;
  }
  logger_.debug("Function with id: {} not found in queue", id);
  return false;
}

bool RunQueue::is_function_queued(RunQueue::Id id) {
  // return false if the id is invalid
  if (id == INVALID_ID) {
    return false;
  }
  // the runner moves a function from the queue to running_id_ under this lock, so
  // it is always in one of them until it is done
  std::unique_lock lock(queue_mutex_);
  // return true if the function is the one currently running
  if (id == running_id_) {
    return true;
  }
  // otherwise, check if the function is in the queue
  auto it = std::find_if(priority_function_queue_.begin(), priority_function_queue_.end(),
                         [&](const auto &pf) { return pf.id == id; });
  // return whether or not the function was found
  return it != priority_function_queue_.end();
}

void RunQueue::clear_queue() {
  logger_.debug("Clearing queue");
  decltype(priority_function_queue_) removed; // destroyed without the lock, see add_function()
  std::unique_lock lock(queue_mutex_);
  removed.swap(priority_function_queue_);
}

std::vector<RunQueue::Id> RunQueue::get_queued_ids(bool include_running) {
  std::vector<Id> ids;
  // Note: the vector will be in order of priority, with the highest priority
  // function at the end of the vector
  std::unique_lock lock(queue_mutex_);
  for (const auto &pf : priority_function_queue_) {
    ids.push_back(pf.id);
  }
  // (read once, as the function may be done at any moment)
  const Id running_id = running_id_;
  if (include_running && running_id != INVALID_ID) {
    ids.push_back(running_id);
  }
  return ids;
}

std::optional<RunQueue::Id> RunQueue::get_running_id() {
  // (read once, as the function may be done at any moment)
  const Id running_id = running_id_;
  if (running_id != INVALID_ID) {
    return running_id;
  }
  return std::nullopt;
}

bool RunQueue::manage_queue() {
  logger_.debug("Managing queue");
  // check to see if there are any functions in the queue, and if so, then get
  // the highest priority function and run it. It is taken out of the queue as it is, and
  // destroyed without the lock, see add_function()
  decltype(priority_function_queue_)::node_type next;
  {
    std::unique_lock lock(queue_mutex_);
    if (stop_requested_ || priority_function_queue_.empty()) {
      // there is nothing to run, so return false
      return false;
    }
    // the last one has the highest priority
    next = priority_function_queue_.extract(std::prev(priority_function_queue_.end()));
    // set the running id
    running_id_ = next.value().id;
  }

  logger_.debug("Running function with priority: {}", next.value().priority);
  // run the function
  function_task_ = espp::Task::get_current_id();
  next.value().function();
  // what it has captured goes now, as a part of it: this may call stop() too
  next.value().function = nullptr;
  function_task_ = espp::Task::task_id_t{};

  // clear the running id
  running_id_ = INVALID_ID;

  // return whether or not there are more functions in the queue
  std::unique_lock lock(queue_mutex_);
  return !priority_function_queue_.empty();
}

bool RunQueue::task_fn(std::mutex &, std::condition_variable &, bool &) {
  // run manage queue, and if it returns false, then wait for the queue cv to be
  // notified
  const bool has_more = manage_queue();
  std::unique_lock lock(queue_mutex_);
  if (!has_more) {
    logger_.debug("Waiting for queue to be notified");
    queue_cv_.wait(lock, [&] { return stop_requested_ || !priority_function_queue_.empty(); });
  }

  // NOTE: we should probably sleep here to ensure we don't consume all the CPU

  // return true if the task is being stopped, to indicate that we are ready for that
  return stop_requested_;
}
