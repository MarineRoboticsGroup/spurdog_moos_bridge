#pragma once

#include <arpa/inet.h>
#include <cstring>
#include <string>
#include <sys/socket.h>
#include <unistd.h>
#include <cerrno>
#include <iostream>  // For printing error messages

class SocketClient {
private:
    int sockfd;
    sockaddr_in recvAddr;
    std::string buffer;
    std::string m_ip;
    int m_port;

public:
    SocketClient(const std::string &ip, int port) 
        : sockfd(-1), m_ip(ip), m_port(port), buffer("") {
        memset(&recvAddr, 0, sizeof(recvAddr));
    }

    ~SocketClient() {
        if (sockfd != -1) {
            close(sockfd);
        }
    }

    // Method to open the socket and bind it, returning a string indicating success (empty) or failure (error message)
    std::string open() {
        sockfd = socket(AF_INET, SOCK_DGRAM, 0);
        if (sockfd == -1) {
            return "Error creating socket: " + std::string(strerror(errno));
        }

        recvAddr.sin_family = AF_INET;
        recvAddr.sin_port = htons(m_port);
        recvAddr.sin_addr.s_addr = inet_addr(m_ip.c_str());

        if (bind(sockfd, (sockaddr *) &recvAddr, sizeof(recvAddr)) == -1) {
            close(sockfd);
            sockfd = -1;  // Mark socket as invalid
            return "Error binding socket: " + std::string(strerror(errno));
        }

        return "";  // Success
    }

    // Method to read from the socket, filling the contents string and returning the number of bytes read
    int readSocket(std::string &contents) {
        if (sockfd == -1) {
            std::cerr << "Socket is not open." << std::endl;
            return -1;
        }

        char tempBuffer[1024];
        memset(tempBuffer, 0, sizeof(tempBuffer));

        int n = recvfrom(sockfd, tempBuffer, sizeof(tempBuffer) - 1, 0, nullptr, nullptr);
        if (n > 0) {
            buffer.append(tempBuffer, n);  // Append received data to internal buffer
        } 
        contents = buffer;  // Return the current buffer content
        return n;
    }

    // Method to read a sentence from the buffer using specified start and end characters
    int readSentence(std::string &sentence, std::string start, std::string end) {
        std::string temp;
        int n = readSocket(temp);  // Read from the socket

        if (n > 0) {
            size_t start_pos = buffer.find(start);
            if (start_pos != std::string::npos) {
                size_t end_pos = buffer.find(end, start_pos);
                if (end_pos != std::string::npos) {
                    sentence = buffer.substr(start_pos, end_pos - start_pos + 1);
                    buffer.erase(0, end_pos + 1);  // Remove the processed sentence from the buffer
                    return sentence.size();
                }
            }
        }

        return -1;  // No complete sentence found
    }

    // Method to read a sentence and return an error message (empty if successful, or the error message)
    std::string readSentenceAndReturnError(std::string &sentence, std::string start, std::string end, bool print = false) {
        int n = readSentence(sentence, start, end);
        if (n < 0) {
            if (print) {
                std::cerr << "Error reading sentence from socket." << std::endl;
            }
            return std::string(strerror(errno));
        }
        return ""; 
    }
};
