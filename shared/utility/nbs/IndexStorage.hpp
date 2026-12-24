/*
 * MIT License
 *
 * Copyright (c) 2021 NUbots
 *
 * This file is part of the NUbots codebase.
 * See https://github.com/NUbots/NUbots for further info.
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in all
 * copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
 * SOFTWARE.
 */
#ifndef UTILITY_NBS_INDEXSTORAGE_HPP
#define UTILITY_NBS_INDEXSTORAGE_HPP

#include <cstdint>
#include <filesystem>
#include <fstream>
#include <mio/mmap.hpp>
#include <vector>

namespace utility::nbs {

    /// @brief An entry in an .nbs index file. Packed so it matches the layout in the file
    struct IndexItem {
        /// @brief The hash type of the message
        uint64_t type = 0;
        /// @brief The id field of the message if it exists, else 0 (used for things like camera's id)
        uint32_t subtype = 0;
        /// @brief The timestamp from the protocol buffer if it exists, else the timestamp from the NBS file
        uint64_t timestamp = 0;
        /// @brief The offset of the message from the start of the file
        uint64_t offset = 0;
        /// @brief The length of the packet (including the header)
        uint32_t length = 0;
    } __attribute__((packed));

    /// @brief An index entry, and which of the open .nbs files it belongs to
    struct IndexItemFile {
        /// @brief The actual index.
        IndexItem item;
        /// @brief When we are opening multiple nbs files at once, this indicates which file it is from
        int fileno = 0;
    };

    /// @brief Storage for index entries, kept in memory or, for big indexes, in a memory mapped temporary file
    class IndexStorage {
    public:
        /// @brief Creates empty index storage
        /// @param big_index Whether to keep the entries in a memory mapped temporary file instead of memory
        IndexStorage(bool big_index = false);

        // Delete copy constructor and operator
        IndexStorage(const IndexStorage&)            = delete;
        IndexStorage& operator=(const IndexStorage&) = delete;

        /// @brief Takes ownership of another index's storage
        /// @param other The index storage to move from
        IndexStorage(IndexStorage&& other) noexcept;
        /// @brief Takes ownership of another index's storage
        /// @param other The index storage to move from
        /// @return This index storage
        IndexStorage& operator=(IndexStorage&& other) noexcept;

        /// @brief For a memory-mapped index, finalises it if needed, then unmaps and deletes the temporary file
        ~IndexStorage() noexcept;

        /// @brief Adds an entry to the end of the index
        /// @param item The entry to add
        void push(const IndexItemFile& item);

        /// @brief Pointer to the first entry
        /// @return The pointer
        [[nodiscard]] IndexItemFile* begin();
        /// @brief Pointer past the last entry
        /// @return The pointer
        [[nodiscard]] IndexItemFile* end();
        /// @brief Pointer to the first entry
        /// @return The pointer
        [[nodiscard]] const IndexItemFile* begin() const;
        /// @brief Pointer past the last entry
        /// @return The pointer
        [[nodiscard]] const IndexItemFile* end() const;

        /**
         * @brief Call this when we are finished adding elements to this index and get it ready for read/write access.
         *
         * After this function is called, you can manipulate elements that are already in the list, but you will
         * no longer be able to add or remove elements from the list
         */
        void finalise();

    private:
        /// @brief Whether the entries are kept in a memory mapped temporary file instead of memory
        bool big_index = false;
        /// @brief Whether finalise has been called, so the entries can be read
        bool finalised = false;
        /// @brief The first entry
        IndexItemFile* first = nullptr;
        /// @brief One past the last entry
        IndexItemFile* last = nullptr;

        /// @brief Storage for the data if it is in memory as a vector
        std::vector<IndexItemFile> vector_storage;

        /// @brief The file path that is used if the data is memory mapped
        std::filesystem::path mmap_path;
        /// @brief The file writer used to add elements to the list before it is finalised
        std::ofstream mmap_out;
        /// @brief Storage and for if the data is being memory mapped
        mio::mmap_sink mmap_storage;
    };
}  // namespace utility::nbs

#endif  // UTILITY_NBS_INDEXSTORAGE_HPP
