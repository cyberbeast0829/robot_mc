# 构建上下文 = tools/rmc/web
#   docker build -t rmc-web -f deploy/Dockerfile .
#   docker run --rm -p 8080:80 rmc-web     → http://localhost:8080（localhost 属于安全上下文）
FROM nginx:1.27-alpine

COPY . /usr/share/nginx/html
COPY deploy/nginx-docker.conf /etc/nginx/conf.d/default.conf

EXPOSE 80
