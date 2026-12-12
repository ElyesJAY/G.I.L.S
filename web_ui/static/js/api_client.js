// Appels au serveur (web_ui/http_handlers.py).

/** GET si `body` est absent, sinon POST avec `body` en JSON. Lève une erreur lisible si le serveur refuse. */
export async function callApi(path, body) {
  const response = await fetch(path, body === undefined ? {} : {
    method: "POST",
    headers: { "Content-Type": "application/json" },
    body: JSON.stringify(body),
  });
  const data = await response.json().catch(() => ({}));
  if (!response.ok) throw new Error(data.error || response.statusText);
  return data;
}
