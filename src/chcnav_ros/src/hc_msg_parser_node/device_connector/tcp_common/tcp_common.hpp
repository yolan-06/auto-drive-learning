#ifndef __HC_TCP_COMMON_HPP_
#define __HC_TCP_COMMON_HPP_

#include "device_connector.hpp"

#include <cstring>
#include <iostream>
#include <string>

#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>
#include <sys/types.h>
#include <unistd.h>

class tcp_common : public hc__device_connector
{
private:
    int status = -1;                // 连接状态。 -1 未连接，1 已连接
    std::string host;               // ip
    int port;                       // 端口号
    int socketfd = -1;              // socket fd
    struct sockaddr_in client_addr; // 客户端信息结构体

public:
    tcp_common(std::string host, int port) : hc__device_connector()
    {
        this->host = host;
        this->port = port;

        this->client_addr.sin_family = AF_INET;
        this->client_addr.sin_port = htons(this->port);
        this->client_addr.sin_addr.s_addr = inet_addr(this->host.c_str());
    }

    int connect(void)
    {
        if (this->status != -1)
            this->disconnect();

        // 建立套接字
        this->socketfd = socket(AF_INET, SOCK_STREAM, 0);
        if (this->socketfd < 0)
            return -1;

        const timeval timeout{1, 0};
        if (setsockopt(this->socketfd, SOL_SOCKET, SO_SNDTIMEO, &timeout, sizeof(timeout)) < 0 ||
            ::connect(this->socketfd, (struct sockaddr *)&this->client_addr, sizeof(this->client_addr)) < 0)
        {
            this->disconnect();
            fprintf(stderr, "tcp connect fail!\n");
            return -1;
        }

        fprintf(stdout, "tcp connect success!\n");
        this->status = 1;

        int flag = fcntl(this->socketfd, F_GETFL, 0);
        fcntl(this->socketfd, F_SETFL, flag | O_NONBLOCK);

        return 0;
    }

    void judge_connect_state()
    {
        if(status != 1)
        {
            while (rclcpp::ok())
            {
                if(connect() == 0)
                {
                    RCLCPP_INFO(rclcpp::get_logger("chcnav"), "tcp socket reconnect success");
                    break;
                }
                RCLCPP_ERROR(rclcpp::get_logger("chcnav"), "tcp socket reconnect fail!");
                usleep(3 * 1000 * 1000);
            }
        }
    }

    int write(char *data, unsigned int len)
    {
        while (rclcpp::ok() && this->status != 1)
        {
            fprintf(stderr, "tcp disconnect, reconnect!\n");
            this->connect();
            sleep(1);
        }

        if (!rclcpp::ok())
            return -1;
        int write_bytes = send(this->socketfd, data, len, MSG_NOSIGNAL);
        if (write_bytes == -1)
        {
            printf("socker [%d] send failed\n", this->socketfd);
            this->disconnect();
            return -1;
        }

        return write_bytes;
    }

    int read(char *data, unsigned int maxsize)
    {
        while (rclcpp::ok() && this->status != 1)
        {
            fprintf(stderr, "tcp disconnect, reconnect!\n");
            this->connect();
            sleep(1);
        }

        if (!rclcpp::ok())
            return -1;
        int read_bytes = ::read(this->socketfd, data, maxsize);
        if (read_bytes <= 0)
        {
            if (read_bytes < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR))
                return 0;
            this->disconnect();
        }

        return read_bytes;
    }

    int disconnect(void)
    {
        if (socketfd >= 0)
            close(socketfd);
        socketfd = -1;
        this->status = -1;

        return 0;
    }
};

#endif
