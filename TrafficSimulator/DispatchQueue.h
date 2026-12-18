#ifndef DISPATCH_QUEUE_H
#define DISPATCH_QUEUE_H

#include <string>

// One emergency call waiting to be dispatched.
struct EmergencyRequest {
    int requestId = -1;             // unique id; -1 marks the "queue empty" sentinel
    int startId = -1;               // RoadGraph vertex the responder leaves from
    int goalId = -1;                // RoadGraph vertex of the incident
    std::string callerLocationCode; // intersection code of the caller, e.g. "INT_05"
    int severity = 0;               // 1 (low) .. 5 (critical); informational, order stays FIFO
    long long timestamp = 0;        // logical tick at which the call arrived
};

// Linear structure: singly-linked dynamic FIFO queue.
// Why a linked list: no fixed capacity and no resize-and-copy pause when calls
// burst. (A circular array would also dequeue in O(1); growth is the difference.)
class DispatchQueue {
public:
    // Creates an empty queue. Time: O(1)
    DispatchQueue();
    // Frees every remaining node. Time: O(n)
    ~DispatchQueue();
    // Copying is disabled: a shallow copy would delete the same nodes twice. Time: O(1)
    DispatchQueue(const DispatchQueue&) = delete;
    // Copy assignment is disabled for the same reason. Time: O(1)
    DispatchQueue& operator=(const DispatchQueue&) = delete;

    // Appends a request at the rear. Time: O(1)
    void enqueue(const EmergencyRequest& request);
    // Removes and returns the oldest request; requestId == -1 if empty. Time: O(1)
    EmergencyRequest dequeue();
    // Returns the oldest request without removing it; requestId == -1 if empty. Time: O(1)
    EmergencyRequest peek() const;
    // True when nothing is pending. Time: O(1)
    bool isEmpty() const;
    // Number of pending requests. Time: O(1)
    int size() const;
    // Deletes all pending requests. Time: O(n)
    void clear();

private:
    struct QueueNode {
        EmergencyRequest data; // payload, owned by the node
        QueueNode* next;       // next-younger request, nullptr at the rear
    };
    // Invariant: frontPtr == nullptr  <=>  rearPtr == nullptr  <=>  count == 0.
    QueueNode* frontPtr; // oldest node (dequeue side)
    QueueNode* rearPtr;  // newest node (enqueue side)
    int count;           // number of nodes
};

#endif
