/*
 * MIT License
 *
 * Copyright (c) 2024 NUbots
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

#ifndef UTILITY_OPENAI_OPENAI_HPP
#define UTILITY_OPENAI_OPENAI_HPP


#if OPENAI_VERBOSE_OUTPUT
    #pragma message("OPENAI_VERBOSE_OUTPUT is ON")
#endif

#include <cstdlib>
#include <curl/curl.h>
#include <iostream>
#include <json.hpp>  // nlohmann/json
#include <map>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace utility::openai {

    namespace _detail {

        /// @brief The JSON type used for requests and responses
        using Json = nlohmann::json;

        /// @brief The raw result of an HTTP request
        struct Response {
            /// @brief The response body
            std::string text;
            /// @brief Whether the request failed
            bool is_error = false;
            /// @brief Why the request failed, empty if it succeeded
            std::string error_message;
        };

        /// @brief A simple curl session, inspired by CPR, that sends requests to one URL at a time
        class Session {
        public:
            /// @brief Creates a session with SSL verification turned off
            /// @param throw_exception Whether a failed request throws, rather than logging to stderr
            Session(bool throw_exception) : throw_exception_{throw_exception} {
                initCurl();
                ignoreSSL();
            }

            /// @brief Creates a session that sends requests through a proxy
            /// @param throw_exception Whether a failed request throws, rather than logging to stderr
            /// @param proxy_url The proxy to use
            Session(bool throw_exception, std::string proxy_url) : throw_exception_{throw_exception} {
                initCurl();
                ignoreSSL();
                setProxyUrl(proxy_url);
            }

            /// @brief Frees the curl handle and any multipart form
            ~Session() {
                curl_easy_cleanup(curl_);
                curl_global_cleanup();
                if (mime_form_ != nullptr) {
                    curl_mime_free(mime_form_);
                }
            }

            /// @brief Initialises curl and creates the request handle
            /// @throws std::runtime_error if curl cannot be initialised
            void initCurl() {
                curl_global_init(CURL_GLOBAL_ALL);
                curl_ = curl_easy_init();
                if (curl_ == nullptr) {
                    throw std::runtime_error("curl cannot initialize");  // here we throw it shouldn't happen
                }
            }

            /// @brief Turns off verification of the server's SSL certificate
            void ignoreSSL() {
                curl_easy_setopt(curl_, CURLOPT_SSL_VERIFYPEER, 0L);
            }

            /// @brief Sets the URL for the next request
            /// @param url The full URL
            void setUrl(const std::string& url) {
                url_ = url;
            }

            /// @brief Sets the credentials sent with each request
            /// @param token The API key
            /// @param organization The organisation ID, or empty for none
            void setToken(const std::string& token, const std::string& organization) {
                token_        = token;
                organization_ = organization;
            }
            /// @brief Sends requests through a proxy
            /// @param url The proxy URL
            void setProxyUrl(const std::string& url) {
                proxy_url_ = url;
                curl_easy_setopt(curl_, CURLOPT_PROXY, proxy_url_.c_str());
            }

            /// @brief Sets the body of the next POST request
            /// @param data The body. Must stay alive until the request is sent, as curl does not copy it
            void setBody(const std::string& data);
            /// @brief Sets a multipart form body for the next request, with one file and some text fields
            /// @param filefield_and_filepath The form field name for the file, and the path of the file to send
            /// @param fields The text fields, as name and value
            void setMultiformPart(const std::pair<std::string, std::string>& filefield_and_filepath,
                                  const std::map<std::string, std::string>& fields);

            /// @brief Sends a GET request to the current URL
            /// @return The response
            Response getPrepare();
            /// @brief Sends a POST request to the current URL with the current body
            /// @param contentType The Content-Type header, or empty for none
            /// @return The response
            Response postPrepare(const std::string& contentType = "");
            /// @brief Sends a DELETE request to the current URL
            /// @return The response
            Response deletePrepare();
            /// @brief Sends a request to the current URL with the auth headers, using whatever method is set
            /// @param contentType The Content-Type header, or empty for none
            /// @return The response
            Response makeRequest(const std::string& contentType = "");
            /// @brief URL-encodes a string
            /// @param text The string to encode
            /// @return The encoded string
            std::string easyEscape(const std::string& text);

        private:
            /// @brief curl write callback that appends received data to a string
            /// @param ptr The received data
            /// @param size The size of each element
            /// @param nmemb The number of elements
            /// @param data The string to append to
            /// @return The number of bytes handled
            static size_t writeFunction(void* ptr, size_t size, size_t nmemb, std::string* data) {
                data->append(static_cast<char*>(ptr), size * nmemb);
                return size * nmemb;
            }

        private:
            /// @brief The curl request handle
            CURL* curl_ = nullptr;
            /// @brief The result of the last request
            CURLcode res_{};
            /// @brief The multipart form for the next request, if any
            curl_mime* mime_form_ = nullptr;
            /// @brief The URL for the next request
            std::string url_;
            /// @brief The proxy URL, kept alive because curl does not copy it
            std::string proxy_url_;
            /// @brief The API key
            std::string token_;
            /// @brief The organisation ID, or empty for none
            std::string organization_;

            /// @brief Whether a failed request throws, rather than logging to stderr
            bool throw_exception_ = false;
            /// @brief Stops two requests using the handle at the same time
            std::mutex mutex_request_;
        };

        inline void Session::setBody(const std::string& data) {
            if (curl_) {
                curl_easy_setopt(curl_, CURLOPT_POSTFIELDSIZE, data.length());
                curl_easy_setopt(curl_, CURLOPT_POSTFIELDS, data.data());
            }
        }

        inline void Session::setMultiformPart(const std::pair<std::string, std::string>& fieldfield_and_filepath,
                                              const std::map<std::string, std::string>& fields) {
            // https://curl.se/libcurl/c/curl_mime_init.html
            if (curl_) {
                if (mime_form_ != nullptr) {
                    curl_mime_free(mime_form_);
                    mime_form_ = nullptr;
                }
                curl_mimepart* field = nullptr;

                mime_form_ = curl_mime_init(curl_);

                field = curl_mime_addpart(mime_form_);
                curl_mime_name(field, fieldfield_and_filepath.first.c_str());
                curl_mime_filedata(field, fieldfield_and_filepath.second.c_str());

                for (const auto& field_pair : fields) {
                    field = curl_mime_addpart(mime_form_);
                    curl_mime_name(field, field_pair.first.c_str());
                    curl_mime_data(field, field_pair.second.c_str(), CURL_ZERO_TERMINATED);
                }

                curl_easy_setopt(curl_, CURLOPT_MIMEPOST, mime_form_);
            }
        }

        inline Response Session::getPrepare() {
            if (curl_) {
                curl_easy_setopt(curl_, CURLOPT_HTTPGET, 1L);
                curl_easy_setopt(curl_, CURLOPT_POST, 0L);
                curl_easy_setopt(curl_, CURLOPT_NOBODY, 0L);
            }
            return makeRequest();
        }

        inline Response Session::postPrepare(const std::string& contentType) {
            return makeRequest(contentType);
        }

        inline Response Session::deletePrepare() {
            if (curl_) {
                curl_easy_setopt(curl_, CURLOPT_HTTPGET, 0L);
                curl_easy_setopt(curl_, CURLOPT_NOBODY, 0L);
                curl_easy_setopt(curl_, CURLOPT_CUSTOMREQUEST, "DELETE");
            }
            return makeRequest();
        }

        inline Response Session::makeRequest(const std::string& contentType) {
            std::lock_guard<std::mutex> lock(mutex_request_);

            struct curl_slist* headers = NULL;
            if (!contentType.empty()) {
                headers = curl_slist_append(headers, std::string{"Content-Type: " + contentType}.c_str());
                if (contentType == "multipart/form-data") {
                    headers = curl_slist_append(headers, "Expect:");
                }
            }
            headers = curl_slist_append(headers, std::string{"Authorization: Bearer " + token_}.c_str());
            if (!organization_.empty()) {
                headers = curl_slist_append(headers, std::string{"OpenAI-Organization: " + organization_}.c_str());
            }
            curl_easy_setopt(curl_, CURLOPT_HTTPHEADER, headers);
            curl_easy_setopt(curl_, CURLOPT_URL, url_.c_str());

            std::string response_string;
            std::string header_string;
            curl_easy_setopt(curl_, CURLOPT_WRITEFUNCTION, writeFunction);
            curl_easy_setopt(curl_, CURLOPT_WRITEDATA, &response_string);
            curl_easy_setopt(curl_, CURLOPT_HEADERDATA, &header_string);

            res_ = curl_easy_perform(curl_);

            bool is_error = false;
            std::string error_msg{};
            if (res_ != CURLE_OK) {
                is_error  = true;
                error_msg = "OpenAI curl_easy_perform() failed: " + std::string{curl_easy_strerror(res_)};
                if (throw_exception_) {
                    throw std::runtime_error(error_msg);
                }
                else {
                    std::cerr << error_msg << '\n';
                }
            }

            return {response_string, is_error, error_msg};
        }

        inline std::string Session::easyEscape(const std::string& text) {
            char* encoded_output = curl_easy_escape(curl_, text.c_str(), static_cast<int>(text.length()));
            const auto str       = std::string{encoded_output};
            curl_free(encoded_output);
            return str;
        }

        /// @brief Forward declaration for the category structs
        class OpenAI;

        /// @brief Lists and describes the models available in the API
        struct CategoryModel {
            /// @brief GET models: lists the available models, with basic information such as the owner
            /// @return The list of models
            Json list();
            /// @brief GET models/{model}: gets basic information about a model, such as the owner and permissions
            /// @param model The model ID
            /// @return The model
            Json retrieve(const std::string& model);

            /// @brief Creates the category
            /// @param openai The client to send requests through
            CategoryModel(OpenAI& openai) : openai_{openai} {}

        private:
            /// @brief The client to send requests through
            OpenAI& openai_;
        };

        /// @brief Given a prompt, returns one or more predicted completions
        struct CategoryCompletion {
            /// @brief POST completions: creates a completion for a prompt
            /// @param input The request body
            /// @return The completion
            Json create(Json input);

            /// @brief Creates the category
            /// @param openai The client to send requests through
            CategoryCompletion(OpenAI& openai) : openai_{openai} {}

        private:
            /// @brief The client to send requests through
            OpenAI& openai_;
        };

        /// @brief Given a conversation, returns one or more predicted chat completions
        struct CategoryChat {
            /// @brief POST chat/completions: creates a chat completion for a conversation
            /// @param input The request body
            /// @return The chat completion
            Json create(Json input);

            /// @brief Creates the category
            /// @param openai The client to send requests through
            CategoryChat(OpenAI& openai) : openai_{openai} {}

        private:
            /// @brief The client to send requests through
            OpenAI& openai_;
        };

        /// @brief Turns audio into text
        struct CategoryAudio {
            /// @brief POST audio/transcriptions: transcribes audio in its own language
            /// @param input Must contain "file", the audio file path, and "model"
            /// @return The transcription
            Json transcribe(Json input);
            /// @brief POST audio/translations: translates audio into English text
            /// @param input Must contain "file", the audio file path, and "model"
            /// @return The translation
            Json translate(Json input);

            /// @brief Creates the category
            /// @param openai The client to send requests through
            CategoryAudio(OpenAI& openai) : openai_{openai} {}

        private:
            /// @brief The client to send requests through
            OpenAI& openai_;
        };

        /// @brief Given a prompt and an instruction, returns an edited version of the prompt
        struct CategoryEdit {
            /// @brief POST edits: creates an edit of a prompt
            /// @param input The request body
            /// @return The edit
            Json create(Json input);

            /// @brief Creates the category
            /// @param openai The client to send requests through
            CategoryEdit(OpenAI& openai) : openai_{openai} {}

        private:
            /// @brief The client to send requests through
            OpenAI& openai_;
        };


        /// @brief Generates images from a prompt and/or an input image
        struct CategoryImage {
            /// @brief POST images/generations: generates an image from a prompt
            /// @param input The request body
            /// @return The generated images
            Json create(Json input);
            /// @brief POST images/edits: edits or extends an image given a prompt
            /// @param input Must contain "image" and "prompt"; "mask", "n", "size", "response_format" and "user" are
            /// optional
            /// @return The edited images
            Json edit(Json input);
            /// @brief POST images/variations: creates variations of an image
            /// @param input Must contain "image"; "n", "size", "response_format" and "user" are optional
            /// @return The image variations
            Json variation(Json input);

            /// @brief Creates the category
            /// @param openai The client to send requests through
            CategoryImage(OpenAI& openai) : openai_{openai} {}

        private:
            /// @brief The client to send requests through
            OpenAI& openai_;
        };

        /// @brief Gets vector representations of inputs for use by machine learning models
        struct CategoryEmbedding {
            /// @brief POST embeddings: creates an embedding vector for the input
            /// @param input The request body
            /// @return The embedding
            Json create(Json input);
            /// @brief Creates the category
            /// @param openai The client to send requests through
            CategoryEmbedding(OpenAI& openai) : openai_{openai} {}

        private:
            /// @brief The client to send requests through
            OpenAI& openai_;
        };

        /// @brief A file to upload
        struct FileRequest {
            /// @brief The path of the file
            std::string file;
            /// @brief What the file is for, such as "fine-tune"
            std::string purpose;
        };

        /// @brief Uploads and manages files used by features such as fine-tuning
        struct CategoryFile {
            /// @brief GET files: lists the uploaded files
            /// @return The list of files
            Json list();
            /// @brief POST files: uploads a file
            /// @param input Must contain "file", the file path, and "purpose"
            /// @return The uploaded file
            Json upload(Json input);
            /// @brief DELETE files/{file}: deletes a file
            /// @param file The file ID
            /// @return The deletion status
            Json del(const std::string& file);
            /// @brief GET files/{file_id}: gets information about a file
            /// @param file_id The file ID
            /// @return The file information
            Json retrieve(const std::string& file_id);
            /// @brief GET files/{file_id}/content: gets the contents of a file
            /// @param file_id The file ID
            /// @return The file contents
            Json content(const std::string& file_id);

            /// @brief Creates the category
            /// @param openai The client to send requests through
            CategoryFile(OpenAI& openai) : openai_{openai} {}

        private:
            /// @brief The client to send requests through
            OpenAI& openai_;
        };

        /// @brief Manages fine-tuning jobs that tailor a model to your own training data
        struct CategoryFineTune {
            /// @brief POST fine-tunes: starts a fine-tuning job
            /// @param input The request body
            /// @return The job
            Json create(Json input);
            /// @brief GET fine-tunes: lists the fine-tuning jobs
            /// @return The list of jobs
            Json list();
            /// @brief GET fine-tunes/{id}: gets information about a job
            /// @param fine_tune_id The job ID
            /// @return The job
            Json retrieve(const std::string& fine_tune_id);
            /// @brief GET fine-tunes/{id}/content: gets the contents of a job
            /// @param fine_tune_id The job ID
            /// @return The job contents
            Json content(const std::string& fine_tune_id);
            /// @brief POST fine-tunes/{id}/cancel: cancels a job
            /// @param fine_tune_id The job ID
            /// @return The cancelled job
            Json cancel(const std::string& fine_tune_id);
            /// @brief GET fine-tunes/{id}/events: gets the status updates for a job
            /// @param fine_tune_id The job ID
            /// @return The list of events
            Json events(const std::string& fine_tune_id);
            /// @brief DELETE models/{model}: deletes a fine-tuned model
            /// @param model The model ID
            /// @return The deletion status
            Json del(const std::string& model);

            /// @brief Creates the category
            /// @param openai The client to send requests through
            CategoryFineTune(OpenAI& openai) : openai_{openai} {}

        private:
            /// @brief The client to send requests through
            OpenAI& openai_;
        };

        /// @brief Checks whether text violates OpenAI's content policy
        struct CategoryModeration {
            /// @brief POST moderations: classifies whether the input violates the content policy
            /// @param input The request body
            /// @return The classification
            Json create(Json input);

            /// @brief Creates the category
            /// @param openai The client to send requests through
            CategoryModeration(OpenAI& openai) : openai_{openai} {}

        private:
            /// @brief The client to send requests through
            OpenAI& openai_;
        };


        /// @brief An OpenAI API client, with one member per API category
        class OpenAI {
        public:
            /// @brief Creates a client
            /// @param token The API key, or empty to read OPENAI_API_KEY
            /// @param organization The organisation ID, or empty for none
            /// @param throw_exception Whether errors throw, rather than logging to stderr
            /// @param api_base_url The base URL, or empty to read OPENAI_API_BASE, falling back to the OpenAI API
            OpenAI(const std::string& token        = "",
                   const std::string& organization = "",
                   bool throw_exception            = true,
                   const std::string& api_base_url = "")
                : session_{throw_exception}
                , token_{token}
                , organization_{organization}
                , throw_exception_{throw_exception} {
                if (token.empty()) {
                    if (const char* env_p = std::getenv("OPENAI_API_KEY")) {
                        token_ = std::string{env_p};
                    }
                }
                if (api_base_url.empty()) {
                    if (const char* env_p = std::getenv("OPENAI_API_BASE")) {
                        base_url = std::string{env_p} + "/";
                    }
                    else {
                        base_url = "https://api.openai.com/v1/";
                    }
                }
                else {
                    base_url = api_base_url;
                }
                session_.setUrl(base_url);
                session_.setToken(token_, organization_);
            }

            OpenAI(const OpenAI&)            = delete;
            OpenAI& operator=(const OpenAI&) = delete;
            OpenAI(OpenAI&&)                 = delete;
            OpenAI& operator=(OpenAI&&)      = delete;

            /// @brief Sends requests through a proxy
            /// @param url The proxy URL
            void setProxy(const std::string& url) {
                session_.setProxyUrl(url);
            }

            /// @brief Sets whether errors throw, rather than logging to stderr
            /// @param throw_exception Whether errors throw
            void setThrowException(bool throw_exception) {
                throw_exception_ = throw_exception;
            }

            /// @brief Sets a multipart form body for the next request, with one file and some text fields
            /// @param filefield_and_filepath The form field name for the file, and the path of the file to send
            /// @param fields The text fields, as name and value
            void setMultiformPart(const std::pair<std::string, std::string>& filefield_and_filepath,
                                  const std::map<std::string, std::string>& fields) {
                session_.setMultiformPart(filefield_and_filepath, fields);
            }

            /// @brief Sends a POST request
            /// @param suffix The endpoint, relative to the base URL
            /// @param data The request body. Ignored for multipart forms, which use setMultiformPart
            /// @param contentType The Content-Type header
            /// @return The parsed response, or null if it was not JSON
            Json post(const std::string& suffix, const std::string& data, const std::string& contentType) {
                setParameters(suffix, data, contentType);
                auto response = session_.postPrepare(contentType);
                if (response.is_error) {
                    trigger_error(response.error_message);
                }

                Json json{};
                if (isJson(response.text)) {

                    json = Json::parse(response.text);
                    checkResponse(json);
                }
                else {
#if OPENAI_VERBOSE_OUTPUT
                    std::cerr << "Response is not a valid JSON";
                    std::cout << "<< " << response.text << "\n";
#endif
                }

                return json;
            }

            /// @brief Sends a GET request
            /// @param suffix The endpoint, relative to the base URL
            /// @param data The request body, usually empty
            /// @return The parsed response, or null if it was not JSON
            Json get(const std::string& suffix, const std::string& data = "") {
                setParameters(suffix, data);
                auto response = session_.getPrepare();
                if (response.is_error) {
                    trigger_error(response.error_message);
                }

                Json json{};
                if (isJson(response.text)) {
                    json = Json::parse(response.text);
                    checkResponse(json);
                }
                else {
#if OPENAI_VERBOSE_OUTPUT
                    std::cerr << "Response is not a valid JSON\n";
                    std::cout << "<< " << response.text << "\n";
#endif
                }
                return json;
            }

            /// @brief Sends a POST request with a JSON body
            /// @param suffix The endpoint, relative to the base URL
            /// @param json The request body
            /// @param contentType The Content-Type header
            /// @return The parsed response, or null if it was not JSON
            Json post(const std::string& suffix,
                      const Json& json,
                      const std::string& contentType = "application/json") {
                return post(suffix, json.dump(), contentType);
            }

            /// @brief Sends a DELETE request
            /// @param suffix The endpoint, relative to the base URL
            /// @return The parsed response, or null if it was not JSON
            Json del(const std::string& suffix) {
                setParameters(suffix, "");
                auto response = session_.deletePrepare();
                if (response.is_error) {
                    trigger_error(response.error_message);
                }

                Json json{};
                if (isJson(response.text)) {
                    json = Json::parse(response.text);
                    checkResponse(json);
                }
                else {
#if OPENAI_VERBOSE_OUTPUT
                    std::cerr << "Response is not a valid JSON\n";
                    std::cout << "<< " << response.text << "\n";
#endif
                }
                return json;
            }

            /// @brief URL-encodes a string
            /// @param text The string to encode
            /// @return The encoded string
            std::string easyEscape(const std::string& text) {
                return session_.easyEscape(text);
            }

            /// @brief Prints the API key to stdout
            void debug() const {
                std::cout << token_ << '\n';
            }

            /// @brief Sets the base URL that endpoints are relative to
            /// @param url The base URL, ending in a slash
            void setBaseUrl(const std::string& url) {
                base_url = url;
            }

            /// @brief Gets the base URL that endpoints are relative to
            /// @return The base URL
            [[nodiscard]] std::string getBaseUrl() const {
                return base_url;
            }

        private:
            /// @brief The base URL that endpoints are relative to
            std::string base_url;

            /// @brief Sets the URL and body for the next request
            /// @param suffix The endpoint, relative to the base URL
            /// @param data The request body. Not set for multipart forms
            /// @param contentType The Content-Type of the request
            void setParameters(const std::string& suffix,
                               const std::string& data,
                               const std::string& contentType = "") {
                auto complete_url = base_url + suffix;
                session_.setUrl(complete_url);

                if (contentType != "multipart/form-data") {
                    session_.setBody(data);
                }

#if OPENAI_VERBOSE_OUTPUT
                std::cout << "<< request: " << complete_url << "  " << data << '\n';
#endif
            }

            /// @brief Reports an error if the response contains one
            /// @param json The parsed response
            void checkResponse(const Json& json) {
                if (json.count("error")) {
                    auto reason = json["error"].dump();
                    trigger_error(reason);

#if OPENAI_VERBOSE_OUTPUT
                    std::cerr << ">> response error :\n" << json.dump(2) << "\n";
#endif
                }
            }

            /// @brief Checks whether a string is valid JSON, by trying to parse it
            /// @param data The string to check
            /// @return Whether it parsed
            bool isJson(const std::string& data) {
                bool rc = true;
                try {
                    auto json = Json::parse(data);  // throws if no json
                }
                catch (std::exception&) {
                    rc = false;
                }
                return (rc);
            }

            /// @brief Throws, or logs to stderr if throwing is turned off
            /// @param msg The error message
            void trigger_error(const std::string& msg) {
                if (throw_exception_) {
                    throw std::runtime_error(msg);
                }
                else {
                    std::cerr << "[OpenAI] error. Reason: " << msg << '\n';
                }
            }

        public:
            /// @brief Model endpoints
            CategoryModel model{*this};
            /// @brief Completion endpoints
            CategoryCompletion completion{*this};
            /// @brief Edit endpoints
            CategoryEdit edit{*this};
            /// @brief Image endpoints
            CategoryImage image{*this};
            /// @brief Embedding endpoints
            CategoryEmbedding embedding{*this};
            /// @brief File endpoints
            CategoryFile file{*this};
            /// @brief Fine-tuning endpoints
            CategoryFineTune fine_tune{*this};
            /// @brief Moderation endpoints
            CategoryModeration moderation{*this};
            /// @brief Chat endpoints
            CategoryChat chat{*this};
            /// @brief Audio endpoints
            CategoryAudio audio{*this};
            // CategoryEngine          engine{*this}; // Not handled since deprecated (use Model instead)

        private:
            /// @brief The curl session requests are sent through
            Session session_;
            /// @brief The API key
            std::string token_;
            /// @brief The organisation ID, or empty for none
            std::string organization_;
            /// @brief Whether errors throw, rather than logging to stderr
            bool throw_exception_ = false;
        };

        /// @brief Converts a bool to "true" or "false"
        /// @param b The bool
        /// @return The string
        inline std::string bool_to_string(const bool b) {
            std::ostringstream ss;
            ss << std::boolalpha << b;
            return ss.str();
        }

        /// @brief Gets the global client, creating it on the first call. Later calls ignore the arguments
        /// @param token The API key, or empty to read OPENAI_API_KEY
        /// @param organization The organisation ID, or empty for none
        /// @param throw_exception Whether errors throw, rather than logging to stderr
        /// @return The global client
        inline OpenAI& start(const std::string& token        = "",
                             const std::string& organization = "",
                             bool throw_exception            = true) {
            static OpenAI instance{token, organization, throw_exception};
            return instance;
        }

        /// @brief Gets the global client, creating it with default settings if needed
        /// @return The global client
        inline OpenAI& instance() {
            return start();
        }

        /// @brief Sends a POST request with a JSON body through the global client
        /// @param suffix The endpoint, relative to the base URL
        /// @param json The request body
        /// @return The parsed response
        inline Json post(const std::string& suffix, const Json& json) {
            return instance().post(suffix, json);
        }

        /// @brief Sends a GET request through the global client
        /// @param suffix The endpoint, relative to the base URL
        /// @return The parsed response
        inline Json get(const std::string& suffix /*, const Json& json*/) {
            return instance().get(suffix);
        }


        /// @brief Gets the model endpoints of the global client
        /// @return The model endpoints
        inline CategoryModel& model() {
            return instance().model;
        }

        /// @brief Gets the completion endpoints of the global client
        /// @return The completion endpoints
        inline CategoryCompletion& completion() {
            return instance().completion;
        }

        /// @brief Gets the chat endpoints of the global client
        /// @return The chat endpoints
        inline CategoryChat& chat() {
            return instance().chat;
        }

        /// @brief Gets the audio endpoints of the global client
        /// @return The audio endpoints
        inline CategoryAudio& audio() {
            return instance().audio;
        }

        /// @brief Gets the edit endpoints of the global client
        /// @return The edit endpoints
        inline CategoryEdit& edit() {
            return instance().edit;
        }

        /// @brief Gets the image endpoints of the global client
        /// @return The image endpoints
        inline CategoryImage& image() {
            return instance().image;
        }

        /// @brief Gets the embedding endpoints of the global client
        /// @return The embedding endpoints
        inline CategoryEmbedding& embedding() {
            return instance().embedding;
        }

        /// @brief Gets the file endpoints of the global client
        /// @return The file endpoints
        inline CategoryFile& file() {
            return instance().file;
        }

        /// @brief Gets the fine-tuning endpoints of the global client
        /// @return The fine-tuning endpoints
        inline CategoryFineTune& fineTune() {
            return instance().fine_tune;
        }

        /// @brief Gets the moderation endpoints of the global client
        /// @return The moderation endpoints
        inline CategoryModeration& moderation() {
            return instance().moderation;
        }

        // Definitions of category methods, documented on their declarations

        inline Json CategoryModel::list() {
            return openai_.get("models");
        }

        inline Json CategoryModel::retrieve(const std::string& model) {
            return openai_.get("models/" + model);
        }

        inline Json CategoryCompletion::create(Json input) {
            return openai_.post("completions", input);
        }

        inline Json CategoryChat::create(Json input) {
            return openai_.post("chat/completions", input);
        }

        inline Json CategoryAudio::transcribe(Json input) {
            openai_.setMultiformPart({"file", input["file"].get<std::string>()},
                                     std::map<std::string, std::string>{{"model", input["model"].get<std::string>()}});

            return openai_.post("audio/transcriptions", std::string{""}, "multipart/form-data");
        }

        inline Json CategoryAudio::translate(Json input) {
            openai_.setMultiformPart({"file", input["file"].get<std::string>()},
                                     std::map<std::string, std::string>{{"model", input["model"].get<std::string>()}});

            return openai_.post("audio/translations", std::string{""}, "multipart/form-data");
        }

        inline Json CategoryEdit::create(Json input) {
            return openai_.post("edits", input);
        }

        inline Json CategoryImage::create(Json input) {
            return openai_.post("images/generations", input);
        }

        inline Json CategoryImage::edit(Json input) {
            std::string prompt = input["prompt"].get<std::string>();  // required
            // Default values
            std::string mask            = "";
            int n                       = 1;
            std::string size            = "1024x1024";
            std::string response_format = "url";
            std::string user            = "";

            if (input.contains("mask")) {
                mask = input["mask"].get<std::string>();
            }
            if (input.contains("n")) {
                n = input["n"].get<int>();
            }
            if (input.contains("size")) {
                size = input["size"].get<std::string>();
            }
            if (input.contains("response_format")) {
                response_format = input["response_format"].get<std::string>();
            }
            if (input.contains("user")) {
                user = input["user"].get<std::string>();
            }
            openai_.setMultiformPart({"image", input["image"].get<std::string>()},
                                     std::map<std::string, std::string>{{"prompt", prompt},
                                                                        {"mask", mask},
                                                                        {"n", std::to_string(n)},
                                                                        {"size", size},
                                                                        {"response_format", response_format},
                                                                        {"user", user}});

            return openai_.post("images/edits", std::string{""}, "multipart/form-data");
        }

        inline Json CategoryImage::variation(Json input) {
            // Default values
            int n                       = 1;
            std::string size            = "1024x1024";
            std::string response_format = "url";
            std::string user            = "";

            if (input.contains("n")) {
                n = input["n"].get<int>();
            }
            if (input.contains("size")) {
                size = input["size"].get<std::string>();
            }
            if (input.contains("response_format")) {
                response_format = input["response_format"].get<std::string>();
            }
            if (input.contains("user")) {
                user = input["user"].get<std::string>();
            }
            openai_.setMultiformPart({"image", input["image"].get<std::string>()},
                                     std::map<std::string, std::string>{{"n", std::to_string(n)},
                                                                        {"size", size},
                                                                        {"response_format", response_format},
                                                                        {"user", user}});

            return openai_.post("images/variations", std::string{""}, "multipart/form-data");
        }

        inline Json CategoryEmbedding::create(Json input) {
            return openai_.post("embeddings", input);
        }

        inline Json CategoryFile::list() {
            return openai_.get("files");
        }

        inline Json CategoryFile::upload(Json input) {
            openai_.setMultiformPart(
                {"file", input["file"].get<std::string>()},
                std::map<std::string, std::string>{{"purpose", input["purpose"].get<std::string>()}});

            return openai_.post("files", std::string{""}, "multipart/form-data");
        }

        inline Json CategoryFile::del(const std::string& file_id) {
            return openai_.del("files/" + file_id);
        }

        inline Json CategoryFile::retrieve(const std::string& file_id) {
            return openai_.get("files/" + file_id);
        }

        inline Json CategoryFile::content(const std::string& file_id) {
            return openai_.get("files/" + file_id + "/content");
        }

        inline Json CategoryFineTune::create(Json input) {
            return openai_.post("fine-tunes", input);
        }

        inline Json CategoryFineTune::list() {
            return openai_.get("fine-tunes");
        }

        inline Json CategoryFineTune::retrieve(const std::string& fine_tune_id) {
            return openai_.get("fine-tunes/" + fine_tune_id);
        }

        inline Json CategoryFineTune::content(const std::string& fine_tune_id) {
            return openai_.get("fine-tunes/" + fine_tune_id + "/content");
        }

        inline Json CategoryFineTune::cancel(const std::string& fine_tune_id) {
            return openai_.post("fine-tunes/" + fine_tune_id + "/cancel", Json{});
        }

        inline Json CategoryFineTune::events(const std::string& fine_tune_id) {
            return openai_.get("fine-tunes/" + fine_tune_id + "/events");
        }

        inline Json CategoryFineTune::del(const std::string& model) {
            return openai_.del("models/" + model);
        }

        inline Json CategoryModeration::create(Json input) {
            return openai_.post("moderations", input);
        }

    }  // namespace _detail

    // Public interface

    using _detail::OpenAI;

    // instance
    using _detail::instance;
    using _detail::start;

    // Generic methods
    using _detail::get;
    using _detail::post;

    // Helper categories access
    using _detail::audio;
    using _detail::chat;
    using _detail::completion;
    using _detail::edit;
    using _detail::embedding;
    using _detail::file;
    using _detail::fineTune;
    using _detail::image;
    using _detail::model;
    using _detail::moderation;

    using _detail::Json;

}  // namespace utility::openai

#endif  // UTILITY_OPENAI_OPENAI_HPP
