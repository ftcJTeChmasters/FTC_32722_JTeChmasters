package org.firstinspires.ftc.teamcode.robot.debug;

import android.content.Context;

import org.firstinspires.ftc.teamcode.config.RobotConstants;

import java.io.BufferedReader;
import java.io.BufferedWriter;
import java.io.File;
import java.io.FileInputStream;
import java.io.IOException;
import java.io.InputStreamReader;
import java.io.OutputStream;
import java.io.OutputStreamWriter;
import java.net.InetSocketAddress;
import java.net.ServerSocket;
import java.net.Socket;
import java.net.SocketException;
import java.net.URLDecoder;
import java.nio.charset.StandardCharsets;
import java.util.List;
import java.util.Locale;

/**
 * Read-only HTTP access to completed match recordings.
 */
public final class MatchPlaybackServer {
    private static final MatchPlaybackServer INSTANCE = new MatchPlaybackServer();

    private volatile String status = "Not started";
    private volatile String lastError = "";
    private ServerSocket serverSocket;
    private Context context;
    private Thread serverThread;

    private MatchPlaybackServer() { }

    public static MatchPlaybackServer getInstance() {
        return INSTANCE;
    }

    public synchronized String start(Context appContext) {
        if (RobotConstants.DISABLE_MATCH_PLAYBACK_SERVER) {
            status = "Disabled by configuration";
            return status;
        }
        if (serverThread != null && serverThread.isAlive()) {
            return status;
        }
        closeServerSocket();
        try {
            context = appContext.getApplicationContext();
            serverSocket = new ServerSocket();
            serverSocket.setReuseAddress(true);
            serverSocket.bind(new InetSocketAddress(RobotConstants.MATCH_PLAYBACK_SERVER_PORT));
            serverSocket.setSoTimeout(RobotConstants.MATCH_PLAYBACK_ACCEPT_TIMEOUT_MS);
            serverThread = new Thread(this::serve, "FTC-MatchPlaybackServer");
            serverThread.setDaemon(true);
            serverThread.start();
            status = "Read-only match service on port " + RobotConstants.MATCH_PLAYBACK_SERVER_PORT;
            lastError = "";
        } catch (IOException exception) {
            status = "Stopped: " + exception.getMessage();
            lastError = status;
            closeServerSocket();
        }
        return status;
    }

    public String getStatus() {
        return status;
    }

    public String getLastError() {
        return lastError;
    }

    private void serve() {
        while (!serverSocket.isClosed()) {
            try {
                Socket client = serverSocket.accept();
                client.setSoTimeout(RobotConstants.MATCH_PLAYBACK_CLIENT_TIMEOUT_MS);
                try (Socket managedClient = client) {
                    handleRequest(managedClient);
                } catch (IOException exception) {
                    lastError = "Request failed: " + exception.getMessage();
                }
            } catch (SocketException exception) {
                if (!serverSocket.isClosed()) {
                    lastError = "Server socket failed: " + exception.getMessage();
                    status = "Stopped: " + lastError;
                    closeServerSocket();
                }
                return;
            } catch (java.net.SocketTimeoutException ignored) {
                // Periodically re-check server shutdown state.
            } catch (IOException exception) {
                lastError = "Could not accept request: " + exception.getMessage();
                status = "Stopped: " + lastError;
                closeServerSocket();
                return;
            }
        }
    }

    private void handleRequest(Socket client) throws IOException {
        BufferedReader reader = new BufferedReader(new InputStreamReader(
                client.getInputStream(),
                StandardCharsets.UTF_8
        ));
        String requestLine = readBoundedLine(
                reader,
                RobotConstants.MATCH_PLAYBACK_MAX_REQUEST_LINE_CHARS
        );
        if (requestLine == null) {
            sendText(client.getOutputStream(), "400 Bad Request", "Invalid request");
            return;
        }
        String[] parts = requestLine.split(" ");
        if (parts.length < 2) {
            sendText(client.getOutputStream(), "400 Bad Request", "Invalid request");
            return;
        }

        String method = parts[0].toUpperCase(Locale.ROOT);
        String path = parts[1].split("\\?", 2)[0];
        int headerCount = 0;
        String line;
        while (headerCount < RobotConstants.MATCH_PLAYBACK_MAX_HEADERS) {
            line = readBoundedLine(reader, RobotConstants.MATCH_PLAYBACK_MAX_HEADER_LINE_CHARS);
            if (line == null || line.isEmpty()) {
                break;
            }
            headerCount++;
            // Read and discard request headers.
        }

        if ("OPTIONS".equals(method)) {
            writeHeaders(client.getOutputStream(), "204 No Content", "text/plain", 0L);
            return;
        }
        if (!"GET".equals(method)) {
            sendText(client.getOutputStream(), "405 Method Not Allowed", "Only GET and OPTIONS are supported");
            return;
        }
        if ("/health".equals(path)) {
            sendJson(client.getOutputStream(), "200 OK", "{\"status\":\"ok\"}");
        } else if ("/matches".equals(path)) {
            sendJson(client.getOutputStream(), "200 OK", createMatchListJson());
        } else if (path.startsWith("/matches/")) {
            sendMatchFile(client.getOutputStream(), path.substring("/matches/".length()));
        } else {
            sendText(client.getOutputStream(), "404 Not Found", "Not found");
        }
    }

    private String createMatchListJson() {
        List<MatchRecorder.SavedMatch> matches =
                MatchRecorder.getInstance().listSavedMatches(context);
        StringBuilder json = new StringBuilder("{\"matches\":[");
        for (int index = 0; index < matches.size(); index++) {
            MatchRecorder.SavedMatch match = matches.get(index);
            if (index > 0) {
                json.append(',');
            }
            json.append("{\"name\":").append(quote(match.name))
                    .append(",\"sizeBytes\":").append(match.sizeBytes)
                    .append(",\"lastModified\":").append(match.lastModified).append('}');
        }
        return json.append("]}").toString();
    }

    private void sendMatchFile(OutputStream output, String encodedFilename) throws IOException {
        String filename = URLDecoder.decode(encodedFilename, "UTF-8");
        File file = MatchRecorder.getInstance().findSavedMatch(context, filename);
        if (file == null) {
            sendText(output, "404 Not Found", "Saved match not found");
            return;
        }

        writeHeaders(output, "200 OK", "application/x-ndjson; charset=utf-8", file.length());
        try (FileInputStream input = new FileInputStream(file)) {
            byte[] buffer = new byte[RobotConstants.MATCH_PLAYBACK_COPY_BUFFER_BYTES];
            int count;
            while ((count = input.read(buffer)) != -1) {
                output.write(buffer, 0, count);
            }
            output.flush();
        }
    }

    private static String readBoundedLine(BufferedReader reader, int maximumCharacters) throws IOException {
        StringBuilder line = new StringBuilder(Math.min(maximumCharacters, 128));
        int character;
        while ((character = reader.read()) != -1) {
            if (character == '\n') {
                break;
            }
            if (character == '\r') {
                continue;
            }
            if (line.length() >= maximumCharacters) {
                throw new IOException("HTTP line exceeds configured length limit");
            }
            line.append((char) character);
        }
        return character == -1 && line.length() == 0 ? null : line.toString();
    }

    private void sendJson(OutputStream output, String statusLine, String body) throws IOException {
        byte[] bytes = body.getBytes(StandardCharsets.UTF_8);
        writeHeaders(output, statusLine, "application/json; charset=utf-8", bytes.length);
        output.write(bytes);
        output.flush();
    }

    private void sendText(OutputStream output, String statusLine, String body) throws IOException {
        byte[] bytes = body.getBytes(StandardCharsets.UTF_8);
        writeHeaders(output, statusLine, "text/plain; charset=utf-8", bytes.length);
        output.write(bytes);
        output.flush();
    }

    private void writeHeaders(
            OutputStream output,
            String statusLine,
            String contentType,
            long contentLength
    ) throws IOException {
        BufferedWriter writer = new BufferedWriter(new OutputStreamWriter(output, StandardCharsets.UTF_8));
        writer.write("HTTP/1.1 " + statusLine + "\r\n");
        writer.write("Content-Type: " + contentType + "\r\n");
        writer.write("Content-Length: " + contentLength + "\r\n");
        writer.write("Access-Control-Allow-Origin: *\r\n");
        writer.write("Access-Control-Allow-Methods: GET, OPTIONS\r\n");
        writer.write("Access-Control-Allow-Headers: Content-Type\r\n");
        writer.write("Connection: close\r\n\r\n");
        writer.flush();
    }

    private static String quote(String value) {
        return "\"" + value.replace("\\", "\\\\").replace("\"", "\\\"") + "\"";
    }

    private synchronized void closeServerSocket() {
        if (serverSocket != null) {
            try {
                serverSocket.close();
            } catch (IOException exception) {
                lastError = "Could not close match server socket: " + exception.getMessage();
            }
        }
    }
}
