#include "DispatchQueue.h"

DispatchQueue::DispatchQueue() : frontPtr(nullptr), rearPtr(nullptr), count(0) {}

DispatchQueue::~DispatchQueue() { clear(); }

void DispatchQueue::enqueue(const EmergencyRequest& request) {
    QueueNode* node = new QueueNode{request, nullptr};
    if (rearPtr == nullptr) {
        frontPtr = node; // first element: both ends point at it
    } else {
        rearPtr->next = node;
    }
    rearPtr = node;
    ++count;
}

EmergencyRequest DispatchQueue::dequeue() {
    if (frontPtr == nullptr) return EmergencyRequest(); // sentinel
    QueueNode* oldest = frontPtr;
    EmergencyRequest result = oldest->data; // copy out before deleting
    frontPtr = oldest->next;
    if (frontPtr == nullptr) rearPtr = nullptr; // removed the last node
    delete oldest;
    --count;
    return result;
}

EmergencyRequest DispatchQueue::peek() const {
    return frontPtr == nullptr ? EmergencyRequest() : frontPtr->data;
}

bool DispatchQueue::isEmpty() const { return frontPtr == nullptr; }

int DispatchQueue::size() const { return count; }

void DispatchQueue::clear() {
    while (frontPtr != nullptr) dequeue(); // iterative: stack-safe for any length
}
