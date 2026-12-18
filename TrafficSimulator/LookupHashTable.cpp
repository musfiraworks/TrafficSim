#include "LookupHashTable.h"
#include <cstdlib>
#include <fstream>
#include <sstream>

LookupHashTable::LookupHashTable(int initialBuckets)
    : buckets(nullptr), bucketCount(initialBuckets < 1 ? 31 : initialBuckets), itemCount(0) {
    buckets = new LookupEntry*[bucketCount](); // () zero-initialises every head
}

LookupHashTable::~LookupHashTable() {
    clear();
    delete[] buckets;
}

int LookupHashTable::hashKey(const std::string& key, int modulus) {
    unsigned long long hash = 0; // unsigned: overflow wraps, which is well defined
    for (std::size_t i = 0; i < key.size(); ++i) {
        hash = hash * 31ULL + static_cast<unsigned char>(key[i]);
    }
    return static_cast<int>(hash % static_cast<unsigned long long>(modulus));
}

void LookupHashTable::insert(const std::string& key, int recordId, const std::string& label) {
    if (key.empty()) return;
    const int index = hashKey(key, bucketCount);
    for (LookupEntry* e = buckets[index]; e != nullptr; e = e->next) {
        if (e->key == key) { // duplicate key: update in place
            e->recordId = recordId;
            e->label = label;
            return;
        }
    }
    buckets[index] = new LookupEntry{key, recordId, label, buckets[index]}; // head insert
    ++itemCount;
    // Cast first: integer division would hide any load factor below 1.
    if (static_cast<float>(itemCount) / bucketCount > 0.75f) rehash(bucketCount * 2 + 1);
}

void LookupHashTable::rehash(int newBucketCount) {
    LookupEntry** bigger = new LookupEntry*[newBucketCount]();
    for (int i = 0; i < bucketCount; ++i) {
        LookupEntry* e = buckets[i];
        while (e != nullptr) {
            LookupEntry* following = e->next; // save before relinking
            const int index = hashKey(e->key, newBucketCount);
            e->next = bigger[index];
            bigger[index] = e;
            e = following;
        }
    }
    delete[] buckets; // only the old array; the nodes moved across
    buckets = bigger;
    bucketCount = newBucketCount;
}

bool LookupHashTable::search(const std::string& key, LookupEntry& outEntry) const {
    for (const LookupEntry* e = buckets[hashKey(key, bucketCount)]; e != nullptr; e = e->next) {
        if (e->key == key) {
            outEntry = *e;
            outEntry.next = nullptr; // never leak an internal pointer
            return true;
        }
    }
    return false;
}

bool LookupHashTable::remove(const std::string& key) {
    // Pointer-to-link: head and middle removal use the same code.
    LookupEntry** link = &buckets[hashKey(key, bucketCount)];
    while (*link != nullptr) {
        if ((*link)->key == key) {
            LookupEntry* doomed = *link;
            *link = doomed->next;
            delete doomed;
            --itemCount;
            return true;
        }
        link = &(*link)->next;
    }
    return false;
}

int LookupHashTable::size() const { return itemCount; }

int LookupHashTable::getBucketCount() const { return bucketCount; }

void LookupHashTable::clear() {
    for (int i = 0; i < bucketCount; ++i) {
        while (buckets[i] != nullptr) {
            LookupEntry* doomed = buckets[i];
            buckets[i] = doomed->next;
            delete doomed;
        }
    }
    itemCount = 0;
}

bool LookupHashTable::loadFromFile(const std::string& filename) {
    std::ifstream in(filename);
    if (!in) return false;
    clear();
    std::string line;
    while (std::getline(in, line)) {
        if (!line.empty() && line[line.size() - 1] == '\r') line.erase(line.size() - 1); // CRLF
        std::istringstream fields(line);
        std::string key, idText, label;
        if (!std::getline(fields, key, '|') || !std::getline(fields, idText, '|')) continue;
        std::getline(fields, label); // label may be empty
        char* end = nullptr;
        const long id = std::strtol(idText.c_str(), &end, 10);
        if (key.empty() || idText.empty() || *end != '\0') continue; // malformed line
        insert(key, static_cast<int>(id), label);
    }
    return true;
}

bool LookupHashTable::saveToFile(const std::string& filename) const {
    std::ofstream out(filename);
    if (!out) return false;
    for (int i = 0; i < bucketCount; ++i) {
        for (const LookupEntry* e = buckets[i]; e != nullptr; e = e->next) {
            out << e->key << '|' << e->recordId << '|' << e->label << '\n';
        }
    }
    return static_cast<bool>(out);
}
