import init, { createPage } from './pkg/aeroscore_web.js';

onmessage = async ({ data: file }) => {
  try {
    const [content] = await Promise.all([file.arrayBuffer(), init()]);
    const page = createPage(file.name, new Uint8Array(content), progress => postMessage({ progress }));
    postMessage({ page });
  } catch (error) {
    console.error(error);
    postMessage({ error: error.message });
  }
};
