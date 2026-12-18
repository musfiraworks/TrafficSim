#ifndef LOOKUP_HASH_TABLE_H
#define LOOKUP_HASH_TABLE_H

#include <string>

// One key -> record mapping, also a node of a bucket chain.
struct LookupEntry {
    std::string key;             // unique code, e.g. "INT_05" or "AMB_01"
    int recordId = -1;           // RoadGraph vertex id of the intersection / station
    std::string label;           // human-readable description
    LookupEntry* next = nullptr; // next entry in the same bucket
};

// Separate-chaining hash table with automatic rehashing above load factor 0.75.
class LookupHashTable {
public:
    // Creates m empty buckets (values below 1 fall back to 31). Time: O(m)
    explicit LookupHashTable(int initialBuckets = 31);
    // Frees all chains and the bucket array
    ~LookupHashTable();
    // Copying is disabled: the table owns raw pointers.
    LookupHashTable(const LookupHashTable&) = delete;
    // Copy assignment is disabled for the same reason
    LookupHashTable& operator=(const LookupHashTable&) = delete;

    // Adds a key, or updates it in place if it exists; empty keys are ignored.
    // Time: O(1) average, O(n) worst
    void insert(const std::string& key, int recordId, const std::string& label);
    // Copies the matching entry into outEntry (next = nullptr). Time: O(1) average, O(n) worst
    bool search(const std::string& key, LookupEntry& outEntry) const;
    // Unlinks and deletes a key. Time: O(1) average, O(n) worst
    bool remove(const std::string& key);
    // Number of stored entries. Time: O(1)
    int size() const;
    //getter , can access private class
    int getBucketCount() const;
    // Deletes every entry but keeps the bucket array. Time: O(n + m)
    void clear();
    // Replaces contents from "key|recordId|label" lines, skipping bad lines.
    // Returns false (contents untouched) if the file cannot be opened. Time: O(n) average
    bool loadFromFile(const std::string& filename);
    // Writes every entry as "key|recordId|label". Time: O(n + m)
    bool saveToFile(const std::string& filename) const;

private:
    LookupEntry** buckets; // owned array of chain heads
    int bucketCount;       // m
    int itemCount;         // n

    // Polynomial rolling hash (multiplier 31) reduced modulo m. Time: O(key length)
    static int hashKey(const std::string& key, int modulus);
    // Relinks every node into a larger bucket array (no node reallocation). Time: O(n + m)
    void rehash(int newBucketCount);
};

#endif
