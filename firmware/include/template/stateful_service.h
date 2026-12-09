#pragma once

#include <list>
#include <functional>
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <string>

#include <template/state_result.h>

using StateUpdateCallback = std::function<void(const std::string &originId)>;

template <class T>
class StatefulService {
  public:
    template <typename... Args>
    StatefulService(Args &&...args) : state_(std::forward<Args>(args)...), mutex_(xSemaphoreCreateRecursiveMutex()) {}

    void addUpdateHandler(StateUpdateCallback callback) {
        if (callback) updateHandlers_.push_back(std::move(callback));
    }

    StateUpdateResult update(std::function<StateUpdateResult(T &)> stateUpdater, const std::string &originId) {
        lock();
        StateUpdateResult result = stateUpdater(state_);
        unlock();
        notifyStateChange(originId, result);
        return result;
    }

    StateUpdateResult updateWithoutPropagation(std::function<StateUpdateResult(T &)> stateUpdater) {
        lock();
        StateUpdateResult result = stateUpdater(state_);
        unlock();
        return result;
    }

    void read(std::function<void(T &)> stateReader) {
        lock();
        stateReader(state_);
        unlock();
    }

    T &state() { return state_; }

    void read(std::function<void(const T &)> stateReader) const {
        const_cast<StatefulService *>(this)->lock();
        stateReader(state_);
        const_cast<StatefulService *>(this)->unlock();
    }

  private:
    T state_;

    inline void lock() { xSemaphoreTakeRecursive(mutex_, portMAX_DELAY); }
    inline void unlock() { xSemaphoreGiveRecursive(mutex_); }

    void notifyStateChange(const std::string &originId, StateUpdateResult result) {
        if (result != StateUpdateResult::CHANGED) return;
        for (const StateUpdateCallback &handler : updateHandlers_) handler(originId);
    }

    SemaphoreHandle_t mutex_;
    std::list<StateUpdateCallback> updateHandlers_;
};
